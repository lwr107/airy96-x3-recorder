"""Inspect INSV tails and extract camera-domain timestamps from qualified records."""
import json
import math
import struct
import subprocess
from fractions import Fraction
from statistics import median

from preview_mapping import SCALES, intervals, monotone_match

MAGIC = b"8db42d694ccc418790edff439fe026bf"
EXPOSURE_FIELDS = ("record_index", "timestamp_raw", "exposure_value_raw",
                   "camera_timestamp_ns", "exposure_s", "record_id", "record_format")


def protobuf_fields(data):
    p=0; result={}
    def varint():
        nonlocal p
        v=0
        for i in range(10):
            if p>=len(data): raise ValueError('truncated protobuf')
            b=data[p]; p+=1; v|=(b&127)<<(7*i)
            if b<128: return v
        raise ValueError('invalid varint')
    while p<len(data):
        key=varint(); tag,wire=key>>3,key&7
        if not tag: raise ValueError('invalid protobuf tag')
        if wire==0: value=varint()
        elif wire in (1,5):
            length=8 if wire==1 else 4; value=data[p:p+length]; p+=length
        elif wire==2:
            length=varint(); value=data[p:p+length]; p+=length
        else: raise ValueError('unsupported protobuf wire type')
        if p>len(data): raise ValueError('truncated protobuf value')
        if tag in result:
            prior = result[tag]
            result[tag] = (prior if isinstance(prior, list) else [prior]) + [value]
        else:
            result[tag] = value
    return result

def timeline(path):
    # Compressed video packets in presentation order. Verify one packet/frame by decoded frame count
    # and use decoded best-effort timestamps as authoritative display-frame index.
    cmd=['ffprobe','-v','error','-threads','4','-select_streams','v:0','-show_frames','-show_streams',
         '-show_entries','frame=best_effort_timestamp,pts:stream=time_base,width,height,codec_name','-of','json',str(path)]
    proc=subprocess.run(cmd,stdout=subprocess.PIPE,stderr=subprocess.PIPE,check=True)
    if proc.stderr.strip(): raise ValueError('ffprobe decoding error: '+proc.stderr.decode(errors='replace')[:500])
    data=json.loads(proc.stdout)
    if len(data.get('streams',[]))!=1: raise ValueError('missing video stream')
    tb=Fraction(data['streams'][0]['time_base']); frames=[]
    for frame in data.get('frames',[]):
        raw=frame.get('best_effort_timestamp',frame.get('pts'))
        if raw is None: raise ValueError('missing decoded frame timestamp')
        frames.append(int(raw))
    if not frames or any(b<=a for a,b in zip(frames,frames[1:])): raise ValueError('empty or non-increasing frame PTS')
    return frames,tb,data['streams'][0]

def top_level_boxes(read_at, end):
    cursor = 0
    boxes = []
    while cursor + 8 <= end:
        size, name = struct.unpack(">I4s", read_at(cursor, 8))
        header_size = 8
        if size == 1 and cursor + 16 <= end:
            size, = struct.unpack(">Q", read_at(cursor + 8, 8))
            header_size = 16
        if size < header_size or cursor + size > end:
            break
        boxes.append({"type": name.decode("ascii", errors="backslashreplace"),
                      "offset": cursor, "end": cursor + size, "header_size": header_size})
        cursor += size
    return boxes, cursor


def inspect_tail(path):
    report = {"bytes": path.stat().st_size, "status": "unsupported", "records": []}
    records = {}
    with path.open("rb") as reader:
        end = report["bytes"]

        def read_at(offset, length):
            if offset < 0 or length < 0 or offset + length > end:
                raise ValueError("record outside file")
            reader.seek(offset)
            return reader.read(length)

        boxes, box_end = top_level_boxes(read_at, end)
        report.update(top_level_boxes=boxes, last_top_level_box_end=box_end,
                      terminal_72_all_zero=end >= 72 and not any(read_at(end-72, 72)))
        if end < 40 or read_at(end-32, 32) != MAGIC:
            report["reason"] = "ExtraInfo terminal signature absent"
            if end > box_end:
                size = min(2**20, end-box_end)
                if not any(read_at(end-size, size)) and size == end-box_end:
                    report["zero_suffix_after_complete_boxes_bytes"] = size
            return report, records

        total, version = struct.unpack("<II", read_at(end-40, 8))
        report["extra_info_version"] = version
        report["declared_length"] = total
        if version == 2:
            if not 0 < total <= min(end-40, 2**20):
                report.update(status="invalid", reason="invalid V2 JSON length")
                return report, records
            try:
                meta = json.loads(read_at(end-40-total, total))
                report["v2_json_keys"] = sorted(meta) if isinstance(meta, dict) else []
            except (ValueError, UnicodeError):
                report.update(status="invalid", reason="invalid V2 JSON")
                return report, records
            report["reason"] = "V2 JSON inspected; no qualified independent exposure layout"
            return report, records
        if version != 3:
            report["reason"] = "unknown ExtraInfo version"
            return report, records
        try:
            lo, hi = end-total, end-72
            if not 72 <= total <= end:
                raise ValueError("invalid V3 declared size")
            wrapper = boxes[-1] if boxes and boxes[-1]["type"] == "inst" else {}
            boxed = (wrapper.get("end") == end and wrapper["header_size"] == 8 and
                     (wrapper["offset"] + 8 == lo or
                      (wrapper["offset"] + 18 == lo and not any(read_at(lo-10, 10)))))
            if not boxed and box_end != lo:
                raise ValueError("ExtraInfo does not start at a complete media box boundary")
            report["layout"] = "boxed_v3" if boxed else "bare_v3"
            entries = []
            if hi-lo >= 6 and read_at(hi-6, 2) == b"\x00\x00":
                size, = struct.unpack("<I", read_at(hi-4, 4))
                start = hi-6-size
                if start < lo or size % 10 or size > 1_000_000:
                    raise ValueError("invalid V3 directory")
                for rid, fmt, length, offset in struct.iter_unpack("<BBII", read_at(start, size)):
                    if not any((rid, fmt, length, offset)):
                        continue
                    pos = lo + offset
                    if not rid or pos+length+6 > start:
                        raise ValueError("invalid indexed record bounds")
                    if read_at(pos+length, 6) != struct.pack("<BBI", fmt, rid, length):
                        raise ValueError("indexed record footer disagrees with directory")
                    entries.append((pos, rid, fmt, length))
                if any(a[0]+a[3]+6 > b[0] for a, b in zip(sorted(entries), sorted(entries)[1:])):
                    raise ValueError("overlapping V3 records")
            else:
                cursor = hi
                while cursor > lo:
                    if cursor-lo < 6 or len(entries) >= 4096:
                        raise ValueError("invalid V3 sequential footer")
                    fmt, rid, length = struct.unpack("<BBI", read_at(cursor-6, 6))
                    cursor -= length+6
                    if not rid or cursor < lo:
                        raise ValueError("invalid V3 sequential bounds")
                    entries.append((cursor, rid, fmt, length))

            for pos, rid, fmt, size in sorted(entries):
                report["records"].append({"id": rid, "format": fmt, "offset": pos, "bytes": size})
                if rid in (1, 4, 6, 12, 61, 128) and size <= 64*1024**2:
                    records.setdefault(rid, []).append((fmt, read_at(pos, size)))
            report["status"] = "measured"
        except ValueError as exc:
            report.update(status="invalid", reason=str(exc))
            return report, {}

    return report, records


def unique_record(records, rid, expected_fmt):
    found = records.get(rid, [])
    if len(found) != 1 or found[0][0] != expected_fmt:
        raise ValueError(f"record {rid} missing, repeated, or unsupported format")
    return found[0][1]


def camera_exposures(records, relative_pts, rid=4, allow_anchor_match=True):
    """Return raw exposure rows even when the tick scale or frame link is unresolved."""
    meta_raw = unique_record(records, 1, 1)
    meta = protobuf_fields(meta_raw)
    for tag in (24, 62, 64):
        if isinstance(meta.get(tag), list):
            raise ValueError(f"ambiguous protobuf field {tag}")
    summary = {"protobuf_fields": sorted(meta), "anchor_raw": meta.get(24),
               "raw_imu_layout_flag": meta.get(62), "pts_strategy": meta.get(64),
               "exposure_record_id": rid}
    payload = unique_record(records, rid, 0)
    if not payload or len(payload) % 16:
        raise ValueError("unsupported flat exposure record length")
    raw = list(struct.iter_unpack("<qd", payload))
    ticks = [t for t, _ in raw]
    if min(ticks) < 0 or any(d <= 0 for d in intervals(ticks)):
        raise ValueError("non-increasing or negative exposure timestamps")
    if any(not math.isfinite(v) or v < 0 for _, v in raw):
        raise ValueError("invalid shutter-duration values")

    matches = {}
    anchor = meta.get(24)
    period = median(intervals(relative_pts)) if len(relative_pts) > 1 else 0
    raw_period = median(intervals(ticks)) if len(ticks) > 1 else 0
    possible = [u for u, s in SCALES.items() if period and .5*period <= raw_period*s <= 2*period]
    scale = SCALES[possible[0]] if len(possible) == 1 else None
    summary.update(status="unsupported", timestamp_unit_hypotheses=possible,
                   median_raw_exposure_interval=raw_period, anchor_match_allowed=allow_anchor_match)
    if scale is not None:
        summary["timestamp_unit"] = possible[0]
        summary["unit_evidence"] = "Flat record cadence checked against decoded frame cadence"
    rows = [(i, t, duration, t*scale if scale else None, duration, rid, 0)
            for i, (t, duration) in enumerate(raw)]
    if not scale or not isinstance(anchor, int) or anchor not in ticks or not period:
        summary["reason"] = "Missing exact first-frame anchor or unqualified timestamp unit"
    elif not allow_anchor_match or meta.get(64, 0) not in (0, 1, 2) or any(r in records for r in (61, 128)):
        summary["reason"] = "Anchor alone does not establish this exposure record's frame mapping"
    else:
        first = ticks.index(anchor)
        relative_records = [(t-anchor)*scale for t in ticks[first:]]
        tolerance = min(5_000_000, round(period*.20))
        for i, j in monotone_match(relative_pts, relative_records, 1, 0, tolerance):
            t, duration = raw[j+first]
            matches[i] = (t*scale, duration, relative_records[j]-relative_pts[i], j+first)
        if matches.get(0, (None,))[0] != anchor*scale:
            matches.clear()
        strategy_two = meta.get(64) == 2
        summary.update(status=("estimated" if strategy_two else "derived") if matches else "unsupported",
                       first_frame_timestamp_ns=anchor*scale, matching_tolerance_ns=tolerance,
                       reason=("Strategy 2 requires independent confirmation of frame indexing; anchor and PTS give a candidate."
                               if strategy_two else "File-local anchored exposure association; exposure phase unspecified"))
    summary.update(exposure_record_count=len(rows), matched_frames=len(matches),
                   unmatched_frames=len(relative_pts)-len(matches))
    return summary, rows, matches
