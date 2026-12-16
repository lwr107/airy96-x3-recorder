#!/usr/bin/env python3
"""Finalize a newly captured V4.4 dataset, or work exclusively on a new offline copy."""
import argparse
import csv
import errno
import hashlib
import json
import os
import re
import shlex
import shutil
import sqlite3
import subprocess
import sys
import tempfile
from collections import Counter, defaultdict, deque
from contextlib import closing
from pathlib import Path

import yaml

from export_pair import PATTERN, downloaded_files, remux, sha
from imu_timing import AXES, process_imu
from preview_mapping import SCALES

HERE = Path(__file__).resolve().parent
UNKNOWN = "unit_unknown"
LENSES = ("00", "10")
CLOCKS = ("batch_callback_host_monotonic_ns", "batch_callback_host_unix_ns",
          "callback_processing_duration_ns", "clock_pair_bracket_ns",
          "imu_dispatch_queue_depth", "timing_queue_depth")


def check(ok, message):
    if not ok:
        raise ValueError(message)


def files(root):
    result = {}
    for p in sorted(root.rglob("*")):
        check(not p.is_symlink() and (p.is_dir() or p.is_file()), f"拒绝链接或特殊文件 {p}")
        if p.is_file():
            result[p.relative_to(root).as_posix()] = p
    return result


def info(path):
    return {"bytes": path.stat().st_size, "sha256": sha(path)}


def read_table(path, required=()):
    with path.open(encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f, strict=True)
        keys = reader.fieldnames or []
        check(keys and all(keys) and len(keys) == len(set(keys)) and set(required) <= set(keys),
              f"{path.name} 表头无效或缺字段 {set(required)-set(keys)}")
        for row in reader:
            check(None not in row and None not in row.values(), f"{path.name}:{reader.line_num} 列数错误")
            yield row


def write_table(path, rows):
    check(rows, f"{path.name} 没有可归档数据")
    fields = list(rows[0])
    with path.open("x", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    result = info(path)
    count = 0
    for count, actual in enumerate(read_table(path), 1):
        expected = rows[count-1]
        check(all(value == ("" if expected.get(key) is None else str(expected[key]))
                  for key, value in actual.items()), f"{path.name} 第 {count} 条回读不一致")
    check(count == len(rows), f"{path.name} 行数不一致")
    result.update(rows=count, columns=fields)
    return result


def verify_bag(bag):
    meta = yaml.safe_load((bag/"metadata.yaml").read_text())["rosbag2_bagfile_information"]
    dbs = sorted(bag.glob("*.db3"))
    check(dbs and [p.name for p in dbs] == sorted(meta["relative_file_paths"]) and
          set(bag.iterdir()) == {*dbs, bag/"metadata.yaml"}, "rosbag 文件不完整或存在未封存文件")
    counts = Counter()
    for path in dbs:
        with closing(sqlite3.connect(path.as_uri()+"?mode=ro&immutable=1", uri=True)) as con:
            check(con.execute("PRAGMA quick_check").fetchall() == [("ok",)], f"{path.name} SQLite 损坏")
            counts.update(dict(con.execute("SELECT topics.name, COUNT(*) FROM topics JOIN messages "
                                           "ON topics.id=messages.topic_id GROUP BY topics.name")))
    declared = {t["topic_metadata"]["name"]: t["message_count"] for t in meta["topics_with_message_count"]}
    check(counts == declared and sum(counts.values()) == meta["message_count"]
          and counts["/points"] and counts["/imu"], "rosbag 双话题消息数量校验失败")
    return counts


def packets(path):
    proc = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_packets",
                           "-show_data_hash", "sha256", "-show_entries",
                           "packet=data_hash:stream=width,height,codec_name", "-of", "json", str(path)],
                          capture_output=True, timeout=600, check=True)
    data = json.loads(proc.stdout)
    hashes = [r["data_hash"] for r in data["packets"]]
    check(not proc.stderr.strip() and len(data["streams"]) == 1 and hashes, f"视频无效 {path.name}")
    return data["streams"][0], hashes


def verify_media(x, report):
    manifest = json.loads((x/"download_manifest.json").read_text())["files"]
    originals = sorted(p for p in x.iterdir() if p.suffix.lower() == ".insv")
    check(len(originals) == 2 and set(manifest) == {p.name for p in originals}, "INSV 数量或导出清单不符")
    pair = [PATTERN.fullmatch(p.name) for p in originals]
    check(all(pair) and [m[2] for m in pair] == list(LENSES) and
          (pair[0][1], pair[0][3]) == (pair[1][1], pair[1][3]), "INSV 镜头或组号不符")
    keep = set()
    sizes = []
    for i, p in enumerate(originals):
        mp4 = p.with_suffix(".mp4")
        entry = manifest[p.name]
        cam = report["camera"][f"lens{i}"]
        check(entry["sdk_return"] is True and entry["progress_complete"] is True and
              entry["size_bytes"] == entry["sdk_total_bytes"] == entry["sdk_current_bytes"] == p.stat().st_size > 0,
              f"{p.name} SDK 下载不完整")
        check(cam["insv"] == p.name and cam["mp4"] == mp4.name and cam["video_status"] == "measured"
              and cam["download"]["status"] == "measured", f"{p.name} 时间线未通过分析")
        stream, hashes = packets(p)
        check((stream, hashes) == packets(mp4) and len(hashes) == cam["insv_video"]["frame_count"]
              == cam["mp4_video"]["frame_count"], f"{mp4.name} 与 INSV 视频包或帧数不一致")
        check([stream[k] for k in ("width", "height", "codec_name")] ==
              [cam["insv_video"][k] for k in ("width", "height", "codec_name")], f"{p.name} 媒体信息不符")
        cam["packet_validation"] = dict(count=len(hashes), status="identical",
                                        sha256=hashlib.sha256("\n".join(hashes).encode()).hexdigest(),
                                        method="ffprobe v:0 packet SHA256 in demux order")
        sizes.append([stream["width"], stream["height"]])
        keep.update((p, mp4))
    check(sizes[0] == sizes[1], "两镜头分辨率不一致")
    return keep, sizes[0]


def snapshot(stage, size, camera_log):
    ref = yaml.safe_load((HERE/"x3_reference.yaml").read_text())
    events = camera_log.read_text(errors="replace") if camera_log.exists() else ""
    serials = {hashlib.sha256(v.encode()).hexdigest()
               for v in re.findall(r"serial=([a-zA-Z0-9]+)\b", events)}
    same_device = serials == {ref["serial_sha256"]}
    usable = same_device and size == ref["reference_size_px"]
    doc = {"projection_model": ref["model"]["model"], "resolution_px": size}
    for i, lens in enumerate(LENSES):
        values = ref["lens_"+lens]
        doc[f"cam{i}"] = {
            "intrinsics": {k: values["intrinsics"][k] for k in ("fx", "fy", "cx", "cy", "xi")} if usable else None,
            "distortion": values["distortion"] if usable else None,
        }
    doc["extrinsics"] = {
        "cam1_from_cam0": ref["cam1_from_cam0"] if same_device else None,
        "cam1_from_x3_imu": None,
        "cam1_from_airy96": {"R": [[1, 0, 0], [0, 1, 0], [0, 0, 1]], "t_m": [0.0, 0.08, 0.08]},
    }
    dest = stage/"calibration.yaml"
    dest.write_text(yaml.safe_dump(doc, sort_keys=False))
    check(yaml.safe_load(dest.read_text()) == doc, "标定快照回读失败")
    return {"reference_serial_match": same_device, "reference_size_match": size == ref["reference_size_px"],
            "intrinsics": "candidate_unverified" if usable else "unavailable",
            "cam1_from_cam0": "factory_derived" if same_device else "unavailable",
            "cam1_from_x3_imu": "unavailable", "cam1_from_airy96": "user_supplied"}


def continuity(root, raw_rows, batch_rows, scale):
    """Original V4.4 continuity checks using the scale qualified by imu_timing."""
    ticks = []
    if scale:
        ticks = [int(row["camera_timestamp_raw"])*scale for row in raw_rows if row["record_type"] == "sample"]
    unique_ticks = sorted(set(ticks))
    device_gaps = [b-a for a,b in zip(unique_ticks, unique_ticks[1:])]
    ordered_batches = sorted(batch_rows, key=lambda r: int(r['batch_id']))
    mono = [int(r['batch_callback_host_monotonic_ns']) for r in ordered_batches]
    unix = [int(r['batch_callback_host_unix_ns']) for r in ordered_batches]
    callback_gaps = [b-a for a,b in zip(mono, mono[1:])]
    offsets = [u-m for u,m in zip(unix, mono)]
    callback_durations = [int(r.get('callback_processing_duration_ns') or 0) for r in ordered_batches]
    dispatch_depths = [int(r.get('imu_dispatch_queue_depth') or 0) for r in ordered_batches]
    timing_depths = [int(r.get('timing_queue_depth') or 0) for r in ordered_batches]
    reversals = sum(1 for a,b in zip(ticks, ticks[1:]) if b < a)
    threshold = 50_000_000
    device_large = [x for x in device_gaps if x > threshold]
    callback_large = [x for x in callback_gaps if x > threshold]
    logger_stats = {}
    camera_log = root/'camera.log'
    logger_stats_present = False
    if camera_log.is_file():
        text = camera_log.read_text(errors='replace')
        matches = re.findall(r'\[X3_TIMING\] ([^\r\n]+)', text)
        if matches:
            logger_stats_present = True
            for token in matches[-1].split():
                if '=' in token:
                    k, v = token.split('=', 1)
                    try: logger_stats[k] = int(v)
                    except ValueError: logger_stats[k] = v
    logger_error_keys = ('timing_enqueue_errors','timing_write_errors','imu_dispatch_enqueue_errors','imu_callback_errors')
    logger_errors = sum(int(logger_stats.get(k, 0) or 0) for k in logger_error_keys)
    count_mismatch = logger_stats_present and (
        int(logger_stats.get('timing_imu_batches', -1)) != len(ordered_batches) or
        int(logger_stats.get('timing_imu_samples', -1)) != len(raw_rows) or
        int(logger_stats.get('imu_dispatch_batches', -1)) != len(ordered_batches) or
        int(logger_stats.get('imu_dispatch_samples', -1)) != len(raw_rows)
    )
    callback_reversals = sum(1 for a,b in zip(mono, mono[1:]) if b <= a)
    unix_reversals = sum(1 for a,b in zip(unix, unix[1:]) if b <= a)
    offset_range = max(offsets)-min(offsets) if offsets else None
    has_gap = bool(device_large or callback_large or reversals or callback_reversals)
    queue_backlog = max(dispatch_depths or [0]) > 1000 or max(timing_depths or [0]) > 1000
    callback_slow = max(callback_durations or [0]) > 50_000_000
    continuity_status = ('logger_stats_missing' if not logger_stats_present else
                         'logger_errors' if logger_errors or count_mismatch else
                         'gap_detected' if has_gap else
                         'queue_backlog' if queue_backlog or callback_slow else
                         'host_wall_clock_step_suspected' if offset_range is not None and offset_range > 5_000_000 else
                         'unit_unknown' if not scale else
                         'no_gap_over_threshold_observed')
    return {
        'status': continuity_status,
        'gap_threshold_ns': threshold,
        'raw_sample_rows': len(raw_rows),
        'distinct_device_timestamps': len(unique_ticks),
        'device_timestamp_reversals_in_sdk_order': reversals,
        'device_gaps_over_50ms': len(device_large) if scale else None,
        'max_device_gap_ns': max(device_gaps) if device_gaps else None,
        'max_device_gap_ms': max(device_gaps)/1e6 if device_gaps else None,
        'sdk_batch_count': len(ordered_batches),
        'host_callback_gaps_over_50ms': len(callback_large),
        'host_callback_timestamp_reversals_or_duplicates': callback_reversals,
        'host_unix_timestamp_reversals_or_duplicates': unix_reversals,
        'max_host_callback_gap_ns': max(callback_gaps) if callback_gaps else None,
        'max_host_callback_gap_ms': max(callback_gaps)/1e6 if callback_gaps else None,
        'max_callback_processing_duration_ns': max(callback_durations) if callback_durations else None,
        'callback_processing_over_50ms': sum(1 for x in callback_durations if x > 50_000_000),
        'max_imu_dispatch_queue_depth': max(dispatch_depths) if dispatch_depths else None,
        'max_timing_logger_queue_depth': max(timing_depths) if timing_depths else None,
        'queue_backlog_over_1000_batches_or_events': bool(queue_backlog),
        'callback_logger_stats_present': logger_stats_present,
        'callback_logger_stats': logger_stats,
        'callback_logger_errors_total': logger_errors,
        'callback_logger_count_mismatch': bool(count_mismatch),
        'unix_minus_monotonic_offset_min_ns': min(offsets) if offsets else None,
        'unix_minus_monotonic_offset_max_ns': max(offsets) if offsets else None,
        'unix_minus_monotonic_offset_range_ns': offset_range,
        'interpretation': 'A gap is an observed timestamp interval, not proof whether samples were not generated by the camera or lost in SDK/USB delivery.'
    }


class Tables:
    """Track every consumed CSV, including empty diagnostics and derived tables."""
    def __init__(self, root, inputs):
        self.root = root
        self.inputs = inputs
        self.used = set()

    def load(self, path, required=()):
        rows = list(read_table(path, required))
        self.inputs[str(path.relative_to(self.root))]["rows"] = len(rows)
        self.used.add(path)
        return rows


def validate_dispatch(tables, path, rows):
    """Match the lower-precision C++ dispatch view to raw samples, preserving repeats."""
    dispatched = tables.load(path, ("camera_timestamp_us", "host_monotonic_ns", CLOCKS[1], *AXES))
    check(len(dispatched) == len(rows), "X3 IMU 回调分发数量不符")
    by_receipt = defaultdict(deque)
    for row in rows:
        key = (row[CLOCKS[0]], row[CLOCKS[1]], int(row["camera_timestamp_raw"])*1000)
        by_receipt[key].append(row)
    for line, copy in enumerate(dispatched, 2):
        key = (copy["host_monotonic_ns"], copy[CLOCKS[1]], int(copy["camera_timestamp_us"]))
        check(by_receipt[key], f"分发记录第 {line} 行未匹配到原始批次")
        row = by_receipt[key].popleft()
        check(all(format(float(row[k]), ".9f") == copy[k] for k in AXES), f"分发记录第 {line} 行轴值不符")


def merge_imu(x, tables, report):
    raw = x/"imu_sdk_raw.csv"
    legacy = not raw.exists()
    if legacy:
        raw = x/"imu_raw.csv"
    samples = tables.load(raw, ("batch_id", "sample_index", "batch_size", "camera_timestamp_raw", *AXES))
    batches = tables.load(x/"imu_batches.csv", ("batch_id", "raw_samples", "complete"))
    if legacy:
        # V4.4 cleanup already joined the SDK ledger to imu_raw, including callback clocks.
        ledger = [dict(batch_id=r["batch_id"], batch_size=r["raw_samples"],
                       **{k: r[k] for k in CLOCKS}) for r in batches]
    else:
        ledger = tables.load(x/"imu_sdk_batches_raw.csv", ("batch_id", "batch_size", *CLOCKS))
    meta = {r["batch_id"]: r for r in ledger}
    check(len(meta) == len(ledger) == len(batches) > 0, "X3 IMU 批次缺失或重复")
    monotonic_to_unix = {}
    for r in ledger:
        mono, unix = (int(r[k]) for k in CLOCKS[:2])
        check(monotonic_to_unix.setdefault(mono, unix) == unix, "同一批次回调 Monotonic 对应多个 Unix 时间")
        check(all(int(r[k]) >= (1 if k in CLOCKS[:2] else 0) for k in CLOCKS), "X3 批次时钟或队列值非法")
    indices = defaultdict(list)
    for r in samples:
        bid = r["batch_id"]
        check(bid in meta and r["batch_size"] == meta[bid]["batch_size"], f"批次 {bid} 大小不一致")
        indices[bid].append(int(r["sample_index"]))
    for bid, header in meta.items():
        check(sorted(indices[bid]) == list(range(int(header["batch_size"]))), f"批次 {bid} 原始索引不完整")

    # Replay the existing auditor to recover audits removed by legacy cleanup.
    derived = {}

    def collect(name, fields, rows):
        derived[name] = [dict(zip(fields, ("" if v is None else str(v) for v in row))) for row in rows]

    audit = process_imu(samples, ledger, collect, strict=True)
    for field in ("raw_records", "retained_records", "batch_count", "device_unit", "gaps_over_50ms",
                  "identical_duplicates_removed", "conflicting_timestamps", "invalid_samples"):
        check(audit[field] == report["imu_quality"][field], f"X3 IMU 原始数据与分析不一致 {field}")
    unit = audit["device_unit"] or UNKNOWN
    scale = SCALES.get(unit)
    for name, expected in derived.items():
        file = x/name
        if not file.exists() and name == "imu_duplicate_conflict_audit.csv" and legacy:
            continue
        if not file.exists() and not expected:
            continue
        actual = batches if name == "imu_batches.csv" else tables.load(file)
        check(len(actual) == len(expected), f"{name} 行数不一致")
        for row, ref in zip(actual, expected):
            check(ref.items() <= row.items() and all(k in ref or (k in CLOCKS and v == meta[row["batch_id"]][k])
                                                     for k, v in row.items()), f"{name} 与原始数据不一致")
    invalid = {r["source_csv_line"] for r in derived["imu_invalid_samples.csv"]}
    retained = derived["imu.csv"]
    rows = []
    for line, r in enumerate(samples, 2):
        batch = meta[r["batch_id"]]
        check(all(r[k] == batch[k] for k in r.keys() & batch.keys()), "X3 IMU callback clock mismatch")
        rows.append(dict({**r, **batch}, record_type="invalid_sample" if str(line) in invalid else "sample"))
    check(len(rows)-len(invalid) == len(retained)+audit["identical_duplicates_removed"] > 0, "X3 有效样本不一致")
    diag = continuity(x, rows, ledger, scale)
    check(not diag["callback_logger_count_mismatch"] and not diag["callback_logger_errors_total"],
          "X3 日志记录数不一致或写入失败")
    if "imu_continuity" in report:
        report["previous_imu_continuity"] = report["imu_continuity"]
    report["imu_continuity"] = diag
    report["host_unix_clock"] = dict(status="verified", field=CLOCKS[1], source="OnGyroData SDK batch_id",
                                     matched_batch_rows=len(meta), matched_sample_rows=len(rows),
                                     semantics=audit["host_semantics"])
    report["imu_validation"] = dict(raw=len(samples), valid=len(rows)-len(invalid), retained=len(retained),
                                    batches=len(meta), duplicate_audits=len(derived["imu_duplicate_conflict_audit.csv"]), gaps=len(derived["imu_gaps.csv"]),
                                    timestamp_scale_to_ns=scale, audit_replayed_from=raw.name)
    dispatch = x/"imu_sample_raw.csv"
    if dispatch.exists():
        validate_dispatch(tables, dispatch, rows)
    result = []
    for row in rows:
        if row["record_type"] == "sample":
            stamp = ({"camera_timestamp_ns": int(row["camera_timestamp_raw"]) * scale} if scale else
                     {"camera_timestamp_raw": row["camera_timestamp_raw"]})
            result.append({**stamp, **{k: row[k] for k in (*CLOCKS[:2], *AXES, "batch_id", "sample_index")}})
    return result


def merge_airy(a, tables, report, counts):
    stamps = {}
    require_unix = report["capture"].get("airy96_host_unix_required", False)
    for stream in ("points", "imu"):
        path = a/f"{stream}_timestamps.csv"
        bag = tables.load(path, ("index", "lidar_timestamp_ns", "bag_timestamp_ns"))
        check(len(bag) == counts["/"+stream], f"Airy96 {stream} 与 bag 条数不一致")
        for i, r in enumerate(bag):
            check(int(r["index"]) == i and int(r["bag_timestamp_ns"]) > 0, "bag 时间表序号或时间无效")
    for name in ("airy96_host_time_raw.csv", "airy96_host_time.csv"):
        stamp_list = defaultdict(list)
        for i, r in enumerate(tables.load(a/name, ("stream", "host_monotonic_ns"))):
            stream = r["stream"].lstrip("/")
            check(stream in ("points", "imu"), f"Airy96 流名称错误 {stream}")
            raw = "header_sec" in r
            stamp = (int(r["header_sec"])*10**9 + int(r["header_nanosec"]) if raw else int(r["sensor_timestamp_ns"]))
            # Both driver views describe the same callback. The bag has its own clock.
            unix = r.get("host_unix_ns", "")
            mono = int(r["host_monotonic_ns"])
            check(mono > 0 and (not unix or (unix.isdecimal() and int(unix) > 0)),
                  f"{name} 第 {i+2} 行回调时钟无效")
            stamp_list[stream].append((stamp, mono, unix))
        check(all(len(stamp_list[s]) == report["lidar"]["driver_host_time"][s]["rows"] > 0
                  for s in ("points", "imu")), f"{name} 双流记录不完整")
        check(not stamps or stamps == stamp_list, "Airy96 原始与分析时间表不一致")
        stamps = stamp_list
    has_unix = any(u for stream in stamps.values() for _, _, u in stream)
    for stream, samples in stamps.items():
        unix_rows = sum(bool(u) for _, _, u in samples)
        check(not (require_unix or has_unix) or unix_rows == len(samples),
              f"Airy96 {stream} 回调 Unix 时间缺失，已记录 {unix_rows}/{len(samples)}")
        stats = report["lidar"]["driver_host_time"][stream]
        check(stats.get("host_unix_rows", unix_rows) == unix_rows, f"Airy96 {stream} Unix 行数不一致")
        stats["host_unix_rows"] = unix_rows
        stats["host_unix_status"] = "measured" if unix_rows else "unavailable"
    report["lidar"]["host_unix_source"] = (
        "Airy96 ROS callback entry: system_clock immediately after steady_clock, Unix ns" if has_unix else None)
    report["airy96_rows"] = {"imu": len(stamps["imu"])}
    return [dict(sensor_timestamp_ns=stamp, host_monotonic_ns=mono, host_unix_ns=unix)
            for stamp, mono, unix in stamps["imu"]]


def lens_id(value):
    lens = {"lens0": "00", "lens1": "10", "0": "00", "1": "10", "00": "00", "10": "10"}
    check(value in lens, f"未知镜头编号 {value}")
    return lens[value]


def optical_rows(x, tables, report):
    frames = []
    preview = report["preview"]
    indexed = {lens: {} for lens in LENSES}
    exposure_counts = Counter()
    for suffix, kind in (("frame_timestamps", "frame"), ("exposure_records", "exposure"),
                         ("frame_receive_timestamps", "frame_receive"),
                         ("exposure_frame_candidates", "exposure_candidate"),
                         ("inherited_candidates", "inherited_candidate"),
                         ("frame_timestamps_inherited", "inherited_candidate"),
                         ("frame_timestamps_inherited_candidate", "inherited_candidate")):
        for prefix in ("", "lens0_", "lens1_"):
            path = x/f"{prefix}{suffix}.csv"
            if not path.exists():
                continue
            for row in tables.load(path):
                lens = lens_id(prefix[:-1] or row.get("lens") or row.get("lens_id") or
                               ("lens1" if kind == "inherited_candidate" else ""))
                cam = report["camera"]["lens"+str(LENSES.index(lens))]
                row.update(lens_id=lens, record_type=kind)
                if kind == "exposure":
                    check(all(row[k] for k in ("timestamp_raw", "exposure_value_raw")), "镜头曝光字段缺失")
                    exposure_counts[lens] += 1
                    continue
                idx = int(row["frame_index"])
                status = row.get("status")
                if kind == "frame":
                    check(idx not in indexed[lens] and row["pts_ns"] and row["relative_pts_ns"], "帧索引重复或 PTS 缺失")
                    check(status in ("derived", "unsupported", "estimated", "unmatched"), f"帧状态不明 {status}")
                    if status == "derived":
                        check(cam["exposure"]["status"] == "derived" and row["camera_timestamp_ns"],
                              "缺少独立曝光关联证据")
                    else:
                        check(not row["camera_timestamp_ns"], "候选设备时刻不可作为已关联帧时刻")
                    match = status if status in ("derived", "estimated") else "unmatched"
                    indexed[lens][idx] = row
                elif kind == "inherited_candidate":
                    check(lens == "10" and row["candidate_camera_timestamp_ns"], "继承候选格式错误")
                    match = "inherited_candidate_unverified"
                else:
                    match = "candidate_unverified"
                row["match_status"] = match
                frames.append(row)
    stats = {}
    for i, lens in enumerate(LENSES):
        cam = report["camera"][f"lens{i}"]
        exp = cam["exposure"]
        by_index = indexed[lens]
        count = cam["insv_video"]["frame_count"]
        check(sorted(by_index) == list(range(count)), f"镜头 {lens} 帧数或索引不一致")
        check(exposure_counts[lens] == exp.get("exposure_record_count", 0), f"镜头 {lens} 曝光记录数不符")
        status = Counter(r["match_status"] for r in by_index.values())
        candidates = [r for r in frames if r["lens_id"] == lens and r["record_type"] == "exposure_candidate"]
        check(len(candidates) == status["estimated"] and status["derived"] == exp["formal_frame_timestamps"]
              and status["unmatched"] == exp["unmatched_frames"], f"镜头 {lens} 帧关联统计不一致")
        estimated = {j for j, r in by_index.items() if r["match_status"] == "estimated"}
        check({int(r["frame_index"]) for r in candidates} == estimated and
              all(r["status"] == "estimated" and r["candidate_camera_timestamp_ns"] for r in candidates),
              f"镜头 {lens} 曝光候选帧索引或状态不一致")
        stats[lens] = dict(frames=count, **status, exposures=exposure_counts[lens])
    inherited = [r for r in frames if r["record_type"] == "inherited_candidate"]
    prefix = report["camera"].get("inherited_candidate", {}).get("common_pts_prefix_frames", 0)
    expected = {i for i in range(prefix) if indexed["00"][i]["match_status"] in ("derived", "estimated")}
    check(len(inherited) == len(expected) and {int(r["frame_index"]) for r in inherited} == expected,
          "继承候选记录不完整")
    primary = {i: r["camera_timestamp_ns"] for i, r in indexed["00"].items()}
    primary.update({int(r["frame_index"]): r["candidate_camera_timestamp_ns"] for r in frames
                    if r["record_type"] == "exposure_candidate" and r["lens_id"] == "00"})
    for r in inherited:
        idx = int(r["frame_index"])
        check(r["candidate_camera_timestamp_ns"] == primary[idx] and
              r["relative_pts_ns"] == indexed["10"][idx]["relative_pts_ns"] == indexed["00"][idx]["relative_pts_ns"]
              and not r.get("camera_timestamp_ns"), "继承候选与源时间或公共 PTS 不一致")
    stats["10"]["inherited_candidate_unverified"] = len(inherited)
    report["lens_validation"] = stats

    sdk = tables.load(x/"exposure_sdk_raw.csv", ("timestamp_raw", "exposure_time_raw", "host_monotonic_ns"))
    check(len(sdk) == report["sdk_exposure"]["raw_rows"] > 0, "SDK 曝光记录不完整")
    callbacks = tables.load(x/"preview_callbacks_raw.csv", ("stream_index", "camera_timestamp_raw", "host_monotonic_ns"))
    check(Counter(r["stream_index"] for r in callbacks) == preview["raw_stream_counts"] and callbacks,
          "预览回调数量不一致")
    path = x/"preview_packets.csv"
    if path.exists():
        end = 0
        for row in tables.load(path, ("stream_index", "camera_timestamp", "host_monotonic_ns", "offset", "size")):
            check(int(row["offset"]) == end and int(row["size"]) > 0, "预览包偏移或大小异常")
            end += int(row["size"])
        if (x/"preview_video.bin").exists():
            check((x/"preview_video.bin").stat().st_size == end, "预览包索引与视频长度不符")
    check(path.exists() or not (x/"preview_video.bin").exists(), "预览视频缺少 packet 索引")
    logger = report["imu_continuity"]["callback_logger_stats"]
    check(logger.get("timing_video_events", len(callbacks)) == len(callbacks)
          and logger.get("timing_exposure_events", len(sdk)) == len(sdk), "X3 预览或曝光回调计数不符")
    return frames


def validate_mapping(path, report):
    preview = report["preview"]
    expected = {c["candidate_id"]: c["matched"] for v in preview["pairings"].values() for c in v["candidates"]}
    counts = Counter()
    for row in read_table(path, ("candidate_id", "lens_index", "stream_index", "frame_index",
                                 "preview_timestamp_source", "residual_ns", "status")):
        counts[row["candidate_id"]] += 1
        lens = lens_id(row["lens_index"])
        check(row["status"] == "estimated" and 0 <= int(row["frame_index"]) < report["lens_validation"][lens]["frames"],
              "预览候选状态或帧号异常")
    check(counts == Counter(expected), "预览映射候选数量与分析结果不符")
    return sum(counts.values())


def write_frames(stage, x, tables, report, frames):
    path = x/"preview_mapping_candidate_pairs.csv"
    count = validate_mapping(path, report)
    tables.used.add(path)
    tables.inputs[str(path.relative_to(tables.root))]["rows"] = count
    candidates = {(r["lens_id"], r["frame_index"]): r for r in frames if r["record_type"] == "exposure_candidate"}
    inherited = {(r["lens_id"], r["frame_index"]): r for r in frames if r["record_type"] == "inherited_candidate"}
    rows = []
    for row in frames:
        if row["record_type"] != "frame":
            continue
        key = row["lens_id"], row["frame_index"]
        candidate = {}
        if not row["camera_timestamp_ns"]:
            candidate = candidates.get(key) or inherited.get(key) or {}
        status = row["match_status"]
        if candidate.get("record_type") == "inherited_candidate":
            status = "inherited_candidate_unverified"
        rows.append(dict(lens_id=key[0], frame_index=key[1], pts_ns=row["pts_ns"],
                         camera_timestamp_ns=row["camera_timestamp_ns"],
                         candidate_camera_timestamp_ns=candidate.get("candidate_camera_timestamp_ns", ""),
                         timing_status=status, exposure_s=row["exposure_s"] or candidate.get("exposure_s", "")))
    return write_table(stage/"frame.csv", rows)


def diagnostics(a, x, report, tables):
    routes = report["strict_pairing"]["routes"]
    pairs = tables.load(a/"strict_time_pairs.csv", ("source_clock", "target_clock", "status"))
    results = Counter((r["source_clock"]+"_to_"+r["target_clock"], r["status"]) for r in pairs)
    expected = Counter({(k, s): v[s] for k, v in routes.items() for s in ("matched", "unmatched")})
    check(results == expected, "严格时间配对统计不一致")
    report["strict_pairing"]["rows"] = len(pairs)
    report["strict_pairing"]["clock_labels"] = {"camera00": "InstaX3 lens 00", "camera01": "InstaX3 lens 10",
                                                "x3_imu": "InstaX3 IMU", "airy_imu": "Airy96 IMU"}
    report["log_diagnostics"] = {}
    for log in (a/"bag.log", a/"lidar.log", x/"camera.log", x/"export.log"):
        if log.exists():
            lines = log.read_text(errors="replace").splitlines()
            warnings = [line for line in lines if re.search(r"warn|error|fail|异常|失败|超时", line, re.I)]
            report["log_diagnostics"][log.name] = dict(lines=len(lines), warning_count=len(warnings),
                                                        warnings=warnings[-30:], tail=lines[-5:])


def cleanup_plan(root, paths, tables, keep):
    # Only remove identified inputs. A new type of diagnostic requires explicit review.
    a, x = root/"Airy96", root/"InstaX3"
    allowed = {a/k for k in ("capture_status.json", "recording_summary.json", "bag.log", "lidar.log",
                             "analysis_exit_code.txt")}
    allowed.update(x/k for k in ("download_manifest.json", "camera.log", "export.log", "camera_files_before.txt",
                                 "camera_files_after.txt", "card_capture/camera_files.txt", "preview_video.bin",
                                 "01_three_clocks_combined.png", "02_camera_clock.png", "03_monotonic_clock.png",
                                 "04_unix_clock.png", "imu_three_clocks.png", "imu_three_clocks_batch.png"))
    allowed.update(tables.used)
    allowed.update(p.with_suffix(".txt") for p in tables.used)
    remove = []
    for name, p in paths.items():
        if p in keep:
            continue
        if name.startswith("InstaX3/transfer_attempts/"):
            check(p.name in {v.name for v in keep} | {"download.json"} or
                  re.fullmatch(r"after_\d+\.txt", p.name), f"未识别的传输文件 {name}")
        else:
            check(p in allowed, f"未识别的文件，保留现场 {name}")
        remove.append(p)
    return remove


def save_report(root, report):
    dest = root/"recording_summary.json"
    data = (json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False)+"\n").encode()
    with tempfile.NamedTemporaryFile(dir=root, delete=False) as f:
        f.write(data)
        tmp = Path(f.name)
    check(sha(tmp) == hashlib.sha256(data).hexdigest() and json.loads(tmp.read_bytes()) == report, "总报告回读失败")
    tmp.replace(dest)


def cleanup(root, remove, dirs, report):
    errors = {}
    deleted = []
    for path in remove + sorted(dirs, key=lambda p: len(p.parts), reverse=True):
        name = str(path.relative_to(root))
        try:
            if path in dirs:
                path.rmdir()
            else:
                path.unlink()
            deleted.append(name)
        except OSError as exc:
            errors[name] = str(exc)
    report["cleanup"] = dict(deleted=deleted, residuals=errors, status="warning" if errors else "complete")
    if errors:
        lines = ["# 归档残留", "", "Airy96 同时含 points 点云与本机 imu。InstaX3 的 imu.csv 每行一个 SDK 样本。",
                 "以下文件未能自动移除。请先核对校验结果，再按顺序逐项处理。", ""]
        for name, error in errors.items():
            path = root/name
            command = "rmdir -- " if path in dirs else "rm -i -- "
            lines.extend([f"- {name} — {error}", "", "    " + command + shlex.quote(str(path)), ""])
        (root/"README.md").write_text("\n".join(lines))
        report["outputs"]["README.md"] = info(root/"README.md")
        report.update(integrity="warning", quality_pass=False)
        print("归档残留，详见 README.md", file=sys.stderr)
        return False
    return True


def finalize(root, report, exit_code):
    a, x = root/"Airy96", root/"InstaX3"
    check(exit_code == 0, f"采集、导出或分析失败，返回码 {exit_code}")
    check(set(root.iterdir()) == {a, x}, "新数据集根目录必须只有 Airy96 和 InstaX3")
    paths = files(root)
    capture = json.loads((a/"capture_status.json").read_text())
    check(capture["recording_status"] == "complete" and capture["export_exit_code"] == capture["exit_code"] == 0
          and not capture["forced_child_stop"] and (a/"analysis_exit_code.txt").read_text().strip() == "0",
          "录制、导出或分析未正常结束")
    previous = json.loads((a/"recording_summary.json").read_text())
    check(previous["recording_status"] == "complete" and previous["data_integrity_status"] in ("warning", "pass")
          and previous["lidar"]["bag_status"] == "measured", "录制分析不完整")
    report.update(previous)
    report["analysis_source"] = report.get("source")
    report["source"] = str(root)
    report["preview"]["publication"] = "Candidate mapping statistics only"
    report["imu_quality"]["sensor"] = "InstaX3"
    report["lidar"]["sensor"] = "Airy96"
    report.update(quality_pass=False, integrity="pending", capture_status=capture,
                  cleanup={"status": "pending"}, dataset_name=root.name)
    counts = verify_bag(a/"rosbag")
    check(counts == report["lidar"]["bag_counts"], "bag 计数与分析不一致")
    media, size = verify_media(x, report)
    stage = Path(tempfile.mkdtemp(dir=root, prefix=".archive-"))
    report["calibration"] = snapshot(stage, size, x/"camera.log")
    report["inputs"] = {name: info(p) for name, p in paths.items()}
    tables = Tables(root, report["inputs"])
    keep = media | set((a/"rosbag").iterdir())
    outputs = {str(p.relative_to(root)): report["inputs"][str(p.relative_to(root))] for p in sorted(keep)}
    outputs["calibration.yaml"] = info(stage/"calibration.yaml")
    outputs["InstaX3/imu.csv"] = write_table(stage/"imu.csv", merge_imu(x, tables, report))
    outputs["Airy96/timestamps.csv"] = write_table(stage/"timestamps.csv", merge_airy(a, tables, report, counts))
    frames = optical_rows(x, tables, report)
    outputs["InstaX3/frame.csv"] = write_frames(stage, x, tables, report, frames)
    diagnostics(a, x, report, tables)
    report["csv_notes"] = {
        "Airy96/timestamps.csv": "One driver callback per Airy96 IMU message. Legacy host Unix time may be blank. Bag receipt and message header stamps are available in rosbag.",
        "InstaX3/imu.csv": "Every valid SDK sample in callback order, including repeats. All samples in a batch share host receipt clocks. Raw axes have SDK units. If the camera time unit is unknown, camera_timestamp_raw holds unscaled ticks.",
        "InstaX3/frame.csv": "One row per recorded lens frame (00=cam0, 10=cam1). PTS is video time. Camera timestamps come from lens-specific exposure association. Candidate times are estimates. Exposure is in seconds, blank if unavailable. Inherited timing does not imply a shared exposure."
    }
    report["outputs"] = outputs
    report["replaced_inputs"] = {"InstaX3/imu.csv": "Rebuilt from original SDK rows and checked against analysis."}
    report["output_files"] = sorted([*outputs, "recording_summary.json"])
    report["summary_hash_policy"] = "Report SHA256 verified separately on write to avoid self-reference."
    remove = cleanup_plan(root, paths, tables, keep)
    dirs = {p for p in root.rglob("*") if p.is_dir()} - {a, x, a/"rosbag"}
    check(all(d == stage or d == x/"card_capture" or d == x/"card_capture/InstaX3"
              or d == x/"transfer_attempts" or x/"transfer_attempts" in d.parents for d in dirs),
          "存在未知子目录，拒绝清理")
    save_report(root, report)
    # The legacy analysis uses the final name imu.csv. Keep its bytes until every published file passes.
    for p in remove:
        name = str(p.relative_to(root))
        check(sha(p) == report["inputs"][name]["sha256"], f"待清理文件已发生变化 {name}")
    original = stage/"analysis_imu.csv"
    shutil.copyfile(x/"imu.csv", original)
    check(sha(original) == report["inputs"]["InstaX3/imu.csv"]["sha256"], "原分析 IMU 备份不一致")
    remove[remove.index(x/"imu.csv")] = original
    try:
        for name in outputs:
            dest = root/name
            if dest not in keep:
                (stage/dest.name).replace(dest)
        for name, spec in outputs.items():
            check(sha(root/name) == spec["sha256"], f"归档 SHA256 不符 {name}")
        check(set(files(root).values()) == {root/n for n in report["output_files"]} | set(remove), "校验期间文件清单发生变化")
    except Exception:
        # Restore the original analysis table at its old path on publication failure.
        if not (stage/"imu.csv").exists():
            (x/"imu.csv").replace(stage/"imu.csv")
            original.replace(x/"imu.csv")
        raise
    report["archive_validation"] = "pass"
    report["integrity"] = ("warning" if report["data_integrity_status"] != "pass" or
                           report["imu_continuity"]["status"] != "no_gap_over_threshold_observed" else "pass")
    if not cleanup(root, remove, dirs, report):
        report["output_files"] = sorted(files(root))
        save_report(root, report)
        return 2
    check(set(files(root)) == set(report["output_files"]) and
          {p for p in root.rglob("*") if p.is_dir()} == {a, x, a/"rosbag"} and
          set(a.iterdir()) == {a/"rosbag", a/"timestamps.csv"} and
          set(x.iterdir()) == media | {x/"imu.csv", x/"frame.csv"}, "最终目录结构不符合要求")
    save_report(root, report)
    print(f"{root} 归档校验通过，integrity={report['integrity']} quality_pass=false")
    return 0


def process_capture(src, dest, timeout, remux_timeout, options):
    """Inspect an isolated copy, publishing only after compact archive validation."""
    a, x = src/"Airy96", src/"InstaX3"
    capture = json.loads((a/"capture_status.json").read_text())
    check(capture["recording_status"] == "complete" and not capture["forced_child_stop"]
          and capture["exit_code"] == capture["export_exit_code"] == 0, "Capture or download incomplete")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent, prefix=".export-") as tmp:
        work = Path(tmp)/dest.name
        work.mkdir()
        for folder in (a, x):
            check(folder.is_dir() and not folder.is_symlink(), f"Invalid sensor folder {folder}")
            inventory = files(folder)
            target = work/folder.name
            target.mkdir()
            for name, path in inventory.items():
                # Rebuild the small derived tables and report on retries of older captures.
                if ((folder == a and name in ("recording_summary.json", "timestamps.csv", "analysis_exit_code.txt"))
                        or (folder == x and name == "frame.csv")):
                    continue
                out = target/name
                out.parent.mkdir(parents=True, exist_ok=True)
                if (path.parent == a/"rosbag" or
                        (path.parent == x and (path.suffix.lower() in (".insv", ".mp4") or name == "preview_video.bin"))):
                    try:
                        os.link(path, out)
                        continue
                    except OSError as exc:
                        if exc.errno not in (errno.EXDEV, errno.EPERM, errno.EOPNOTSUPP, errno.EMLINK):
                            raise
                shutil.copyfile(path, out)
        camera = work/"InstaX3"
        with (camera/"export.log").open("a") as log:
            for path, _ in list(downloaded_files(camera)):
                if not path.with_suffix(".mp4").exists():
                    remux(path, remux_timeout, log)
        print(f"Inspecting {src.name} (timeout {timeout} s)", flush=True)
        subprocess.run(["timeout", "-k", "5", str(timeout), sys.executable, str(HERE/"analyze_recording.py"),
                        str(work), "--live", *options], check=True)
        (work/"Airy96/analysis_exit_code.txt").write_text("0\n")
        report = {"quality_pass": False, "cleanup": {"status": "skipped"}}
        check(finalize(work, report, 0) == 0, "Archive validation or cleanup failed")
        report.update(source=str(dest), analysis_source=str(src))
        save_report(work, report)
        check(not dest.exists() and not dest.is_symlink(), f"Output already exists: {dest}")
        work.rename(dest)
        print(f"Exported {dest}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    choice = parser.add_mutually_exclusive_group(required=True)
    choice.add_argument("--copy", nargs=2, type=Path, metavar=("SOURCE", "NEW_DIRECTORY"))
    choice.add_argument("--process", nargs=2, type=Path, metavar=("RAW_CAPTURE", "NEW_DIRECTORY"))
    parser.add_argument("--timeout", type=int, default=3600)
    parser.add_argument("--remux-timeout", type=int, default=900)
    parser.add_argument("--analysis-options", nargs=argparse.REMAINDER, default=["--pairing-mode", "EXACT"])
    args = parser.parse_args()
    src, dest = args.process or args.copy
    src, root = src.resolve(strict=True), dest.resolve()
    check(src.is_dir() and src != root and src not in root.parents and not dest.is_symlink()
          and not root.exists(), "Output must be a new directory outside the source capture")
    if args.process:
        try:
            process_capture(src, root, args.timeout, args.remux_timeout, args.analysis_options)
        except subprocess.CalledProcessError as exc:
            print(f"Inspection exited with code {exc.returncode}. Raw capture: {src}", file=sys.stderr)
            return exc.returncode
        return 0
    report = {"quality_pass": False, "cleanup": {"status": "skipped"}}
    files(src)
    root.mkdir(parents=True, exist_ok=False)
    try:
        shutil.copytree(src, root, dirs_exist_ok=True, symlinks=True, copy_function=shutil.copyfile)
        return finalize(root, report, 0)
    except Exception as exc:
        report.update(integrity="failed", quality_pass=False, archive_validation="failed", archive_error=f"{type(exc).__name__}: {exc}")
        if report["cleanup"]["status"] == "pending":
            report["cleanup"]["status"] = "skipped"
        save_report(root, report)
        print(f"归档失败 {root} — {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError) as error:
        sys.exit(f"拒绝归档 — {error}")
