#!/usr/bin/env python3
"""Run V4.2 quality analysis with separate input and output roots."""
import argparse
import csv
import json
import re
import sqlite3
import subprocess
import sys
from collections import Counter, defaultdict
from contextlib import closing
from decimal import Decimal
from pathlib import Path
from statistics import median

from imu_timing import process_imu
from insv_timing import EXPOSURE_FIELDS, camera_exposures, inspect_tail, timeline
from preview_mapping import (MAX_DRIFT_PPM, MIN_COVERAGE, NS, SCALES, assess_units,
                             evaluate_assignments, host_fit, intervals, sequence_candidates, stats)
from strict_pairing import read_anchors, report_pairs

LENS_PATTERN = re.compile(r"(.+)_(00|10)_(\d+)\.insv$", re.I)
PREVIEW_RX = "preview callback receipt using the host monotonic clock"
LEGACY_DOWNLOAD = re.compile(
    r"Download diagnostic: (\S+) local_bytes=(\d+) sdk_total=(\d+) sdk_current=(\d+)")


def read_csv(path, optional=False):
    if optional and not path.is_file():
        return []
    with path.open(newline="", encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def write_csv(path, fields, rows):
    """Save CSV and a two-pass aligned view without holding potentially large tables in memory."""
    widths = [len(name) for name in fields]
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(fields)
        for row in rows:
            cells = ["" if cell is None else str(cell) for cell in row]
            writer.writerow(cells)
            for i, cell in enumerate(cells):
                widths[i] = max(widths[i], len(cell))
    aligned_view(path, path.with_suffix(".txt"), widths)


def aligned_view(path, destination, widths=None):
    if widths is None:
        with path.open(newline="", encoding="utf-8-sig") as f:
            rows = csv.reader(f)
            widths = [len(cell) for cell in next(rows, [])]
            for row in rows:
                for i, cell in enumerate(row[:len(widths)]):
                    widths[i] = max(widths[i], len(cell))
    with path.open(newline="", encoding="utf-8-sig") as f, destination.open("w", encoding="utf-8") as out:
        for row in csv.reader(f):
            out.write("  ".join(cell.ljust(w) for cell, w in zip(row, widths)).rstrip() + "\n")


def validate_download(path, manifest, legacy):
    actual = path.stat().st_size
    entry = manifest.get(path.name)
    if entry:
        ok = (entry.get("sdk_return") is True and entry.get("progress_complete") is True and
              entry.get("size_bytes") == entry.get("sdk_total_bytes") == actual > 0)
        return {**entry, "actual_size_bytes": actual, "status": "measured" if ok else "invalid"}
    if path.name in legacy:
        local, total, current = legacy[path.name]
        ok = actual == local == total == current > 0
        return {"actual_size_bytes": actual, "logged_size_bytes": local,
                "sdk_total_bytes": total, "sdk_current_bytes": current,
                "source": "V4.1 export.log", "status": "measured" if ok else "invalid"}
    return {"actual_size_bytes": actual, "status": "unsupported"}


def get_video(path):
    print(f"Inspecting decoded frame timestamps in {path.name}", flush=True)
    pts, tb, stream = timeline(path)
    absolute = [round(p * tb * NS) for p in pts]
    relative = [round((p-pts[0]) * tb * NS) for p in pts]
    return absolute, relative, {"frame_count": len(pts), "time_base": str(tb), **stream,
                               "frame_intervals": stats(intervals(relative))}


def analyze_cameras(src, out, issue, *, require_mp4):
    named = defaultdict(list)
    for path in src.glob("*"):
        match = LENS_PATTERN.fullmatch(path.name)
        if path.is_file() and match:
            named[match[2]].append(((match[1], match[3]), path))
    report = {}
    frame_data = {}
    manifest_file = src/"download_manifest.json"
    manifest = json.loads(manifest_file.read_text()).get("files", {}) if manifest_file.is_file() else {}
    log_file = src/"export.log"
    legacy = {}
    if log_file.is_file():
        legacy = {name: tuple(map(int, counts))
                  for name, *counts in LEGACY_DOWNLOAD.findall(log_file.read_text(errors="replace"))}
    keys = [items[0][0] for items in (named["00"], named["10"]) if len(items) == 1]
    paired = len(keys) == 2 and keys[0] == keys[1]
    if not paired:
        issue("integrity", "Expected one _00_ and _10_ INSV from the same recording group")

    primary = {}
    for lens, suffix in enumerate(("00", "10")):
        label = f"lens{lens}"
        info = {"exposure": {"status": "unsupported"}, "video_status": "unsupported"}
        report[label] = info
        pts, rel, exposures = [], [], {}
        exposure_rows = []
        if len(named[suffix]) == 1:
            _, path = named[suffix][0]
            info["insv"] = path.name
            info["download"] = validate_download(path, manifest, legacy)
            if info["download"]["status"] != "measured":
                issue("integrity", f"{label} transfer size evidence {info['download']['status']}")
            metadata, records = inspect_tail(path)
            info["metadata"] = metadata
            if lens == 0:
                primary = records
            if metadata["status"] == "invalid":
                issue("integrity", f"{label} ExtraInfo is malformed")
            try:
                pts, rel, info["insv_video"] = get_video(path)
                mp4 = path.with_suffix(".mp4")
                if require_mp4 or mp4.exists() or mp4.is_symlink():
                    _, mp4_rel, info["mp4_video"] = get_video(mp4)
                    info["mp4"] = mp4.name
                    if len(rel) != len(mp4_rel) or any(abs(a-b) > 1_000_000 for a, b in zip(rel, mp4_rel)):
                        raise ValueError("INSV and MP4 decoded frame timelines differ")
                else:
                    info["mp4_video"] = {"status": "absent"}
                info["video_status"] = "measured"
            except (OSError, ValueError, subprocess.CalledProcessError) as exc:
                issue("integrity", f"{label} video: {exc}")
            if rel:
                try:
                    if 4 in records:
                        repeated_primary = lens == 1 and records[4] == primary.get(4)
                        info["exposure"], exposure_rows, exposures = camera_exposures(
                            records, rel, allow_anchor_match=not repeated_primary)
                        if repeated_primary:
                            info["exposure"]["reason"] = "Companion exposure bytes duplicate the primary record"
                    elif lens == 1 and paired and 12 in primary:
                        info["exposure"], exposure_rows, exposures = camera_exposures(
                            primary, rel, rid=12, allow_anchor_match=False)
                        info["exposure"]["record_source"] = "lens0 INSV, explicit secondary-exposure record"
                    else:
                        raise ValueError(metadata.get("reason", "No independent exposure record"))
                except ValueError as exc:
                    info["exposure"]["reason"] = str(exc)

        exposure = info["exposure"]
        exposure.setdefault("matched_frames", 0)
        exposure.setdefault("unmatched_frames", len(rel))
        exposure["formal_frame_timestamps"] = len(exposures) if exposure["status"] == "derived" else 0
        if exposure["status"] != "derived" or len(exposures) != len(rel):
            issue("timing", f"{label} independent frame exposure association {exposure['status']}")
        write_csv(out/f"{label}_exposure_records.csv", EXPOSURE_FIELDS, exposure_rows)
        write_csv(out/f"{label}_frame_timestamps.csv", (
            "frame_index", "pts_ns", "relative_pts_ns", "camera_timestamp_ns", "exposure_s",
            "exposure_record_index", "association_residual_ns", "status"), (
            (i, p, t, *frame_exposure(i, exposure, exposures)) for i, (p, t) in enumerate(zip(pts, rel))))
        if exposure["status"] == "estimated":
            write_csv(out/f"{label}_exposure_frame_candidates.csv", (
                "frame_index", "relative_pts_ns", "candidate_camera_timestamp_ns",
                "exposure_s", "association_residual_ns", "exposure_record_index", "status"),
                ((i, rel[i], *match, "estimated") for i, match in exposures.items()))
        frame_data[lens] = (rel, exposures, exposure["status"])

    a, amatch, _ = frame_data[0]
    b, _, bstatus = frame_data[1]
    prefix = min(len(a), len(b))
    if prefix and a[:prefix] == b[:prefix] and amatch and bstatus == "unsupported":
        write_csv(out/"lens1_inherited_candidates.csv", (
            "frame_index", "relative_pts_ns", "candidate_camera_timestamp_ns", "source_lens", "status"),
            ((i, b[i], amatch[i][0], 0, "inherited_candidate") for i in range(prefix) if i in amatch))
        report["inherited_candidate"] = {"common_pts_prefix_frames": prefix, "status": "inherited_candidate",
                                         "evidence": "Exact shared relative PTS prefix only"}
    return report, frame_data


def frame_exposure(i, exposure, matches):
    if exposure["status"] == "derived" and i in matches:
        t, duration, residual, record = matches[i]
        return t, duration, record, residual, "derived"
    return None, None, None, None, exposure["status"] if i in matches else "unsupported"


def preview_rows(src):
    streams = defaultdict(list)
    counts = Counter()
    anomalies = defaultdict(Counter)
    seen = defaultdict(set)
    previous = {}
    last_host = {}
    for i, row in enumerate(read_csv(src/"preview_callbacks_raw.csv")):
        stream = int(row["stream_index"])
        counts[stream] += 1
        ts = next((row[c] for c in ("camera_timestamp_raw", "camera_timestamp_ns", "camera_timestamp_us",
                                    "camera_timestamp") if c in row and row[c] != ""), None)
        if ts is None:
            raise ValueError("missing Preview timestamp")
        raw, host = int(ts), int(row["host_monotonic_ns"])
        if raw < 0 or host <= 0 or int(row.get("size", 1)) <= 0:
            anomalies[stream]["invalid_or_empty_packets"] += 1
            continue
        if raw in seen[stream]:
            anomalies[stream]["duplicate_device_timestamps"] += 1
        if stream in previous and raw < previous[stream]:
            anomalies[stream]["device_timestamp_reversals"] += 1
        if stream in last_host and host < last_host[stream]:
            anomalies[stream]["host_callback_order_reversals"] += 1
        previous[stream], last_host[stream] = raw, host
        if raw in seen[stream]:
            continue
        seen[stream].add(raw)
        streams[stream].append({"raw": raw, "host_ns": host, "sequence": int(row.get("sequence", i))})
    return streams, counts, anomalies


def analyze_preview(src, out, frame_data, imu_info, issue):
    streams, counts, anomalies = preview_rows(src)
    camera_ranges = {str(lens): [min(v[0] for v in exposures.values()), max(v[0] for v in exposures.values())]
                     for lens, (_, exposures, _) in frame_data.items() if exposures}
    periods = [median(intervals(rel)) for rel, _, _ in frame_data.values() if len(rel) > 1]
    units = assess_units(streams, periods, camera_ranges, imu_info.get("device_to_host", {}))
    if set(streams) != {0, 1}:
        issue("integrity", "Preview callbacks for both expected stream IDs are required")
    clock_maps = {}
    pairings = {}
    pair_reports = {}
    scale = SCALES.get(units["unit"])
    for stream, packets in streams.items():
        if any(anomalies[stream].get(k) for k in ("device_timestamp_reversals", "invalid_or_empty_packets",
                                                 "duplicate_device_timestamps", "host_callback_order_reversals")):
            issue("integrity", f"Preview stream {stream} contains timestamp/packet anomalies")
        if scale and not anomalies[stream].get("device_timestamp_reversals"):
            clock_maps[str(stream)] = host_fit([(p["raw"]*scale, p["host_ns"]) for p in packets])
    pair_csv = []
    for stream in (0, 1):
        packets = streams[stream]
        for lens in (0, 1):
            rel, exposures, exposure_status = frame_data[lens]
            key = f"stream{stream}_lens{lens}"
            pair_reports[key] = {"candidates": [], "search_truncated": False}
            if not scale or not packets or len(rel) < 2 or anomalies[stream].get("device_timestamp_reversals"):
                continue
            if exposures:
                frames = [(i, m[0]) for i, m in sorted(exposures.items())]
                target = "insv_exposure" if exposure_status == "derived" else "insv_exposure_candidate"
            else:
                frames, target = list(enumerate(rel)), "relative_pts"
            period = median(intervals(rel))
            candidates, truncated = sequence_candidates(packets, frames, scale, period, target)
            for idx, candidate in enumerate(candidates):
                candidate_id = f"{key}_{idx}"
                candidate["candidate_id"] = candidate_id
                candidate["unmatched_frames"] = len(rel) - candidate["matched"]
                candidate["offset_at_reference_ns"] = (
                    candidate["target_at_reference_ns"] - candidate["preview_reference_ns"])
                pairs = candidate.pop("pairs")
                pair_csv.extend((candidate_id, stream, lens, p["sequence"], p["raw"], p["host_ns"], i, t, r,
                                 target, "estimated") for p, (i, t), r in pairs)
            pairings[stream, lens] = candidates
            pair_reports[key].update(candidates=candidates, search_truncated=truncated, target=target)
    write_csv(out/"preview_mapping_candidate_pairs.csv", (
        "candidate_id", "stream_index", "lens_index", "callback_sequence", "preview_timestamp_source",
        "callback_host_monotonic_ns", "frame_index", "target_value_ns", "residual_ns", "target", "status"),
        pair_csv)
    decision = evaluate_assignments(pairings, units["unit"])
    if any(pair["search_truncated"] for pair in pair_reports.values()) and decision["mapping_status"] == "unique_candidate":
        decision["mapping_status"] = decision["lens_assignment_status"] = "ambiguous"
        decision.pop("stream_to_lens", None)
        decision.pop("candidate_ids", None)
    if units["status"] == "ambiguous":
        decision["mapping_status"] = "ambiguous"
    for stream, packets in streams.items():
        scaled_intervals = [step*scale for step in intervals([p["raw"] for p in packets])] if scale else []
        nominal = median(periods) if periods else None
        anomalies[stream]["large_intervals"] = sum(step > 1.5*nominal for step in scaled_intervals) if nominal else None
        anomalies[stream]["max_interval_ns"] = max(scaled_intervals, default=None)
    issue("timing", f"Preview to INSV mapping {decision['mapping_status']}; independent validation required")
    return {**decision, "unit_analysis": units, "raw_stream_counts": dict(counts),
            "distinct_timestamps": {str(s): len(p) for s, p in streams.items()},
            "shared_raw_timestamps": len({p["raw"] for p in streams[0]} & {p["raw"] for p in streams[1]}),
            "anomalies": dict(anomalies), "pairings": pair_reports, "device_to_host_receive": clock_maps,
            "host_semantics": PREVIEW_RX, "publication": "Candidate files only"}


def analyze_lidar(src, out, issue):
    topics = {"/points": [], "/imu": []}
    bag = src/"rosbag" if (src/"rosbag").is_dir() else src
    downloads = sorted(bag.glob("*.db3"))
    report = {"bag_file_checks": {}, "bag_counts": {}, "bag_status": "unsupported"}
    if not downloads or not (bag/"metadata.yaml").is_file():
        issue("integrity", "Sealed Airy96 bag or metadata missing")
    else:
        from yaml import safe_load
        metadata = safe_load((bag/"metadata.yaml").read_text())["rosbag2_bagfile_information"]
        declared_files = sorted(metadata["relative_file_paths"])
        declared_counts = {entry["topic_metadata"]["name"]: entry["message_count"]
                           for entry in metadata["topics_with_message_count"]}
        if declared_files != [p.name for p in downloads]:
            issue("integrity", "Bag files differ from metadata.yaml")
        try:
            from rclpy.serialization import deserialize_message
            from sensor_msgs.msg import Imu, PointCloud2
        except ImportError:
            deserialize_message = None
            issue("analysis", "ROS 2 Humble Python unavailable for bag header timestamp extraction")
        counts = Counter()
        for path in downloads:
            # Immutable read-only URI avoids SQLite sidecar creation in source.
            with closing(sqlite3.connect(path.as_uri()+"?mode=ro&immutable=1", uri=True)) as con:
                check = [row[0] for row in con.execute("PRAGMA quick_check")]
                report["bag_file_checks"][path.name] = check
                if check != ["ok"] or path.with_name(path.name+"-wal").exists():
                    issue("integrity", f"{path.name}: SQLite check failed or unsealed WAL exists")
                query = ("SELECT topics.name, COUNT(*) FROM topics JOIN messages "
                         "ON topics.id=messages.topic_id GROUP BY topics.name")
                counts.update(dict(con.execute(query)))
                if deserialize_message:
                    query = ("SELECT topics.name, messages.timestamp, messages.data FROM messages JOIN topics "
                             "ON topics.id=messages.topic_id WHERE topics.name IN ('/points','/imu') "
                             "ORDER BY messages.timestamp,messages.id")
                    for topic, bag_ns, payload in con.execute(query):
                        msg = deserialize_message(payload, PointCloud2 if topic == "/points" else Imu)
                        stamp = msg.header.stamp
                        topics[topic].append((stamp.sec*NS+stamp.nanosec, int(bag_ns)))
        report.update(bag_counts=dict(counts), metadata_counts=declared_counts)
        if (counts == declared_counts and metadata["message_count"] == sum(counts.values())
                and declared_files == [p.name for p in downloads] and all(counts[t] for t in topics)
                and all(v == ["ok"] for v in report["bag_file_checks"].values())
                and not any(p.with_name(p.name+"-wal").exists() for p in downloads)):
            report["bag_status"] = "measured"
        else:
            issue("integrity", "Bag counts, SQLite or expected topic validation failed")

    for topic, stamps in topics.items():
        write_csv(out/f"{topic[1:]}_timestamps.csv", ("index", "lidar_timestamp_ns", "bag_timestamp_ns"),
                  ((i, *row) for i, row in enumerate(stamps)))
    received = defaultdict(list)
    native_raw = src/"airy96_host_time_raw.csv"
    for row in read_csv(native_raw if native_raw.is_file() else src/"airy96_host_time.csv", optional=True):
        t = int(row["sensor_timestamp_ns"]) if "sensor_timestamp_ns" in row else (
            NS*int(row["header_sec"])+int(row["header_nanosec"]))
        # Legacy recordings only logged steady_clock. Never substitute the rosbag time.
        received[row["stream"].lstrip("/")].append(
            (t, int(row["host_monotonic_ns"]), row.get("host_unix_ns", "")))
    write_csv(out/"airy96_host_time.csv", ("stream", "sensor_timestamp_ns", "host_monotonic_ns", "host_unix_ns"),
              ((stream, *sample) for stream, samples in received.items() for sample in samples))
    report["driver_host_time"] = {}
    for stream in ("points", "imu"):
        pairs = [(t, h) for t, h, _ in received[stream]]
        unix_rows = sum(bool(u) for _, _, u in received[stream])
        valid_pairs = [(t, h) for t, h in pairs if t > 0 and h > 0]
        sensor_steps = intervals([t for t, _ in valid_pairs])
        invalid_pairs = len(pairs)-len(valid_pairs)
        if invalid_pairs:
            issue("integrity", f"Airy96 {stream}: {invalid_pairs} nonpositive device/host timestamps")
        bag_stamps = Counter(t for t, _ in topics["/"+stream])
        native_stamps = Counter(t for t, _ in pairs)
        matched = sum((bag_stamps & native_stamps).values())
        reverse = sum(step < 0 for step in sensor_steps)
        if not pairs:
            issue("timing", f"Airy96 native host timestamps missing for {stream}")
        if reverse:
            issue("integrity", f"Airy96 device time reversals for {stream}")
        extra = native_stamps - bag_stamps
        in_span = 0
        if bag_stamps:
            low, high = min(bag_stamps), max(bag_stamps)
            in_span = sum(n for stamp, n in extra.items() if low <= stamp <= high)
        if in_span:
            issue("integrity", f"Airy96 {stream}: {in_span} native timestamps absent inside bag time coverage")
        report["driver_host_time"][stream] = {
            "rows": len(pairs), "host_unix_rows": unix_rows, "bag_correlated_rows": matched,
            "bag_missing_native_stamps": sum(bag_stamps.values())-matched,
            "native_stamps_absent_from_bag": sum(native_stamps.values())-matched,
            "native_stamps_missing_inside_bag_device_range": in_span,
            "native_stamps_outside_bag_device_range": sum(extra.values())-in_span,
            "nonpositive_timing_rows": invalid_pairs, "device_timestamp_reversals": reverse,
            "duplicate_device_timestamps": sum(step == 0 for step in sensor_steps),
            "device_intervals": stats(sensor_steps),
            "device_to_host_receive": host_fit(valid_pairs) if not reverse else {"status": "unsupported"}}
    return report


def cross_sensor(preview, lidar):
    mappings = {}
    for stream, camera_fit in preview.get("device_to_host_receive", {}).items():
        if camera_fit["status"] != "estimated":
            continue
        for sensor, data in lidar.get("driver_host_time", {}).items():
            laser = data["device_to_host_receive"]
            if laser["status"] != "estimated" or laser["a"] <= 0:
                continue
            ratio = camera_fit["a"]/laser["a"]
            ref = camera_fit["device_reference_ns"]
            at_ref = laser["device_reference_ns"] + round(
                (camera_fit["host_receive_at_reference_ns"]-laser["host_receive_at_reference_ns"])/laser["a"])
            mappings[f"stream{stream}_to_airy96_{sensor}"] = {
                "status": "estimated", "preview_reference_ns": ref, "lidar_at_reference_ns": at_ref,
                "a": ratio, "offset_ns": at_ref-ref-round((ratio-1)*ref), "drift_ppm": (ratio-1)*1e6,
                "preview_host_fit_residual_abs": camera_fit["residual_abs"],
                "lidar_host_fit_residual_abs": laser["residual_abs"]}
    insv_candidates = {}
    for key, pairing in preview.get("pairings", {}).items():
        if pairing.get("target") not in ("insv_exposure", "insv_exposure_candidate"):
            continue
        stream = key.split("_")[0]
        for sensor in lidar.get("driver_host_time", {}):
            route = mappings.get(f"{stream}_to_airy96_{sensor}")
            if not route:
                continue
            for c in pairing["candidates"]:
                if min(c["packet_match_rate"], c["frame_match_rate"]) < MIN_COVERAGE:
                    continue
                ref = c["target_at_reference_ns"]
                t = c["preview_reference_ns"]
                mapped = route["lidar_at_reference_ns"] + round(
                    route["a"] * (t-route["preview_reference_ns"]))
                ratio = route["a"]/c["a"]
                insv_candidates[f"{c['candidate_id']}_to_airy96_{sensor}"] = {
                    "status": "estimated", "insv_reference_ns": ref, "lidar_at_reference_ns": mapped,
                    "a": ratio, "drift_ppm": (ratio-1)*1e6}
    return {"status": "estimated" if mappings else "unsupported", "preview_to_lidar_candidates": mappings,
            "insv_to_lidar_candidates": insv_candidates,
            "insv_to_lidar_status": ("ambiguous" if preview.get("mapping_status") == "ambiguous" else "estimated")
            if insv_candidates else "unsupported",
            "evidence": "Regression through host callback receipt times with unknown sensor and USB latency. "
                        "Requires external timing validation."}


def sdk_exposure_summary(src):
    rows = read_csv(src/"exposure_sdk_raw.csv")
    finite = []
    for row in rows:
        timestamp = Decimal(row["timestamp_raw"])
        value = Decimal(row["exposure_time_raw"])
        if timestamp.is_finite() and value.is_finite() and int(row["host_monotonic_ns"]) > 0:
            finite.append(timestamp)
    return {"raw_rows": len(rows), "status": "measured" if rows else "unsupported",
            "invalid_rows": len(rows)-len(finite),
            "raw_timestamp_reversals": sum(d < 0 for d in intervals(finite)),
            "lens_identity": "unsupported", "timestamp_unit": "unsupported",
            "exposure_phase": "unsupported", "exposure_time_unit": "unsupported"}


def strict_streams(lidar, camera):
    def sample(row_id, raw, timestamp, valid=True):
        ns = int(timestamp) if timestamp else None
        return row_id, raw, ns, valid and ns is not None and ns > 0

    streams = {}
    native = read_csv(lidar/"airy96_host_time.csv", optional=True)
    for name in ("points", "imu"):
        streams[f"airy_{name}"] = [
            sample(r["index"], r["lidar_timestamp_ns"], r["lidar_timestamp_ns"])
            for r in read_csv(lidar/f"{name}_timestamps.csv", optional=True)]
        streams[f"airy_{name}_native"] = [
            sample(i, r["sensor_timestamp_ns"], r["sensor_timestamp_ns"])
            for i, r in enumerate(native) if r["stream"] == name]
    streams["x3_imu"] = [sample(f"{r['batch_id']}:{r['sample_index']}", r["device_timestamp_source"],
                               r["camera_timestamp_ns"], r["timestamp_conflict"] == "0")
                         for r in read_csv(camera/"imu.csv", optional=True)]
    for lens in (0, 1):
        streams[f"camera0{lens}"] = [
            sample(r["frame_index"], r["camera_timestamp_ns"], r["camera_timestamp_ns"], r["status"] == "derived")
            for r in read_csv(camera/f"lens{lens}_frame_timestamps.csv", optional=True)]
    return streams


def run(src, out, live=False, *, mode=None, anchors=None, threshold_ns=None, max_drift_ppm=1000):
    source_camera, source_lidar = src/"InstaX3", src/"Airy96"
    camera, lidar = out/"InstaX3", out/"Airy96"
    camera.mkdir(parents=True, exist_ok=True)
    lidar.mkdir(parents=True, exist_ok=True)
    issues = defaultdict(list)

    def issue(group, message):
        issues[group].append(message)

    def section(name, fn, fallback):
        try:
            return fn()
        except (OSError, RuntimeError, ValueError, TypeError, KeyError, sqlite3.Error,
                ArithmeticError, subprocess.CalledProcessError) as exc:
            issue("analysis", f"{name}: {exc}")
            return fallback

    capture_file = source_lidar/"capture_status.json"
    capture = section("capture status", lambda: json.loads(capture_file.read_text()), {}) if capture_file.is_file() else {}
    cameras, frames = section("camera files", lambda: analyze_cameras(source_camera, camera, issue, require_mp4=live),
                              ({}, {i: ([], {}, "unsupported") for i in (0, 1)}))
    imu = section("IMU callbacks", lambda: process_imu(
        read_csv(source_camera/"imu_sdk_raw.csv"), read_csv(source_camera/"imu_sdk_batches_raw.csv", optional=True),
        lambda name, fields, rows: write_csv(camera/name, fields, rows), strict=bool(mode)), {})
    if not imu or imu.get("status") != "derived" or any(imu.get(k) for k in (
            "conflicting_timestamps", "incomplete_batches", "missing_batch_ids", "backward_batch_maxima",
            "intra_batch_timestamp_reversals", "backward_host_batches", "gaps_over_50ms",
            "invalid_samples", "invalid_batch_headers")):
        issue("integrity", "IMU timing or batch quality checks flagged anomalies")
    preview = section("Preview analysis", lambda: analyze_preview(source_camera, camera, frames, imu, issue), {})
    lidar_info = section("Airy96 analysis", lambda: analyze_lidar(source_lidar, lidar, issue), {})
    exposures = section("SDK exposure callbacks", lambda: sdk_exposure_summary(source_camera), {})
    if not exposures.get("raw_rows") or exposures.get("invalid_rows") or exposures.get("raw_timestamp_reversals"):
        issue("integrity", "Raw SDK ExposureData missing or contains timing anomalies")
    for name in ("imu_sdk_raw.csv", "imu_sdk_batches_raw.csv", "exposure_sdk_raw.csv",
                 "preview_callbacks_raw.csv", "preview_packets.csv", "imu_sample_raw.csv"):
        path = source_camera/name
        if path.is_file():
            section(name, lambda: aligned_view(path, camera/path.with_suffix(".txt").name), None)
    legacy_cam = source_camera/"camera.log"
    events = legacy_cam.read_text(errors="replace") if legacy_cam.is_file() else ""
    card_confirmed = "StartRecording return true" in events and "StopRecording return urls=" in events
    event_times = re.findall(r"epoch_us=(\d+) (StartRecording|StopRecording) (begin|return) "
                             r"[^\n]*?elapsed_us=(\d+)(?: host_monotonic_ns=(\d+))?", events)
    capture.update(camera_sd_confirmed=card_confirmed, camera_sdk_events=[
        {"call": call, "step": step, "host_wall_epoch_ns": int(wall)*1000,
         "host_monotonic_ns": int(host) if host else None, "sdk_call_elapsed_ns": int(elapsed)*1000}
        for wall, call, step, elapsed, host in event_times])
    bag_ok = lidar_info.get("bag_status") == "measured"
    status = capture.get("recording_status")
    if not status:
        status = "complete" if card_confirmed and bag_ok else "unknown"
    video_ok = all(cameras.get(f"lens{i}", {}).get("video_status") == "measured" for i in (0, 1))
    if status == "complete" and (not bag_ok or mode and (not card_confirmed or not imu.get("raw_records"))):
        status = "incomplete" if lidar_info else "unknown"
    transfer_ok = all(cameras.get(f"lens{i}", {}).get("download", {}).get("status") == "measured" for i in (0, 1))
    diagnostics = cross_sensor(preview, lidar_info)
    allowed = {"Airy96", "InstaX3"} if live else {"Airy96", "InstaX3", "results"}
    unexpected = sorted(p.name for p in src.iterdir() if p.name not in allowed and
                        (live or not p.name.startswith(".")))
    if not live:
        inventory = []
        for folder in (source_lidar, source_camera):
            for path in sorted(folder.rglob("*")):
                if path.is_file():
                    info = path.stat()
                    inventory.append((str(path.relative_to(src)), info.st_size, info.st_mtime_ns))
        write_csv(lidar/"source_inventory.csv", ("path", "size_bytes", "mtime_epoch_ns"), inventory)
    if unexpected:
        issue("integrity", "Unexpected recording root entries: "+", ".join(unexpected))
    if not video_ok or not bag_ok or not transfer_ok:
        integrity = "incomplete"
    elif issues["analysis"]:
        integrity = "unverified"
    else:
        integrity = "warning" if issues["integrity"] else "pass"
    timing_status = preview.get("mapping_status", "unsupported")
    if timing_status == "unique_candidate":
        timing_status = "unverified"
    strict = section("strict pairing", lambda: report_pairs(
        strict_streams(lidar, camera), mode, read_anchors(anchors), threshold_ns or 0, max_drift_ppm,
        capture.get("airy96_clock") == "sensor",
        lambda name, fields, rows: write_csv(lidar/name, fields, rows)), {}) if mode else {}
    if mode and issues["analysis"] and integrity == "pass":
        integrity = "unverified"
    optics = {
        "shared_clock_status": "unsupported", "actual_exposure_difference_ns": None,
        "exposure_start_ns": "unsupported", "exposure_end_ns": "unsupported",
        "exposure_duration": "recorded when the independent INSV exposure record is decodable",
        "pts": "decoded presentation clock",
        "preview_host_ns": "monotonic callback receipt, not exposure",
        "reason": "No independently verified per-lens exposure phase and common lens clock evidence"}
    report = {
        "recording_status": status, "data_integrity_status": integrity, "timing_status": timing_status,
        "timing_quality_pass": False, "source": str(src), "capture": capture,
        "root_layout": {"expected_directories": ["Airy96", "InstaX3"], "unexpected_visible_entries": unexpected},
        "quality_criteria": {"requires_independent_per_lens_exposure": True,
                             "requires_unique_externally_validated_cross_sensor_mapping": True,
                             "reject_imu_gaps_over_ns": 50_000_000, "candidate_min_coverage": MIN_COVERAGE,
                             "candidate_max_drift_ppm": MAX_DRIFT_PPM},
        "camera": cameras, "lidar": lidar_info, "imu_quality": imu, "preview": preview,
        "cross_sensor": diagnostics, "sdk_exposure": exposures,
        "strict_pairing": strict, "dual_lens_exposure_validation": optics,
        "issues": dict(issues),
    }
    summary = lidar/"recording_summary.json"
    pending = summary.with_suffix(".tmp")
    pending.write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False)+"\n")
    pending.replace(summary)
    print(f"{summary} | recording={status} integrity={integrity} timing={timing_status} quality_pass=false")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--output", type=Path, help="new offline result directory, including under source/results")
    group.add_argument("--live", action="store_true", help="write derived data in a new recording")
    parser.add_argument("--pairing-mode", choices=("EXACT", "CALIBRATED"))
    parser.add_argument("--clock-anchors", type=Path)
    parser.add_argument("--max-residual-ns", type=int)
    parser.add_argument("--max-drift-ppm", type=int, default=1000)
    args = parser.parse_args()
    if args.pairing_mode == "CALIBRATED" and (args.max_residual_ns is None or args.max_residual_ns <= 0
                                            or args.max_drift_ppm <= 0):
        parser.error("CALIBRATED requires an explicit positive --max-residual-ns and positive drift limit")
    if args.pairing_mode != "CALIBRATED" and (args.clock_anchors or args.max_residual_ns is not None):
        parser.error("clock anchors and residual thresholds require CALIBRATED mode")
    src = args.source.resolve()
    if not all((src/name).is_dir() for name in ("Airy96", "InstaX3")):
        parser.error("source must contain Airy96 and InstaX3")
    out = src if args.live else args.output.resolve()
    if args.live:
        if not (src/"Airy96"/"capture_status.json").is_file() or (src/"Airy96"/"recording_summary.json").exists():
            parser.error("--live requires a new capture")
    else:
        if out == src or (src in out.parents and src/"results" not in out.parents):
            parser.error("offline output must be a new directory under source/results or outside source")
        out.mkdir(parents=True, exist_ok=False)
    report = run(src, out, args.live, mode=args.pairing_mode, anchors=args.clock_anchors,
                 threshold_ns=args.max_residual_ns, max_drift_ppm=args.max_drift_ppm)
    if report["issues"].get("analysis"):
        return 2
    return 3 if args.live and args.pairing_mode and report["data_integrity_status"] == "incomplete" else 0


if __name__ == "__main__":
    sys.exit(main())
