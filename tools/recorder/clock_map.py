"""Estimate X3 timestamp offsets from motion in a completed compact archive."""
import argparse
import csv
import json
import math
import os
import sqlite3
import struct
import subprocess
import sys
import tempfile
from contextlib import closing
from pathlib import Path
from statistics import median

import numpy as np
import yaml

NS = 1_000_000_000
STEP_NS = 2_000_000


def read_csv(path):
    with path.open(newline="") as src:
        return list(csv.DictReader(src))


def bag_gyro(bag):
    """Read sensor_msgs/Imu header and angular velocity from ROS 2 CDR1."""
    meta = yaml.safe_load((bag/"metadata.yaml").read_text())["rosbag2_bagfile_information"]
    stamps, speed = [], []
    for name in meta["relative_file_paths"]:
        with closing(sqlite3.connect((bag/name).as_uri()+"?mode=ro&immutable=1", uri=True)) as db:
            query = """SELECT data FROM messages JOIN topics ON topics.id=topic_id
                       WHERE name='/imu' AND type='sensor_msgs/msg/Imu' AND serialization_format='cdr'
                       ORDER BY messages.timestamp, messages.id"""
            for (raw,) in db.execute(query):
                if raw[:2] not in (b"\x00\x00", b"\x00\x01"):
                    raise ValueError("Unsupported /imu CDR encoding")
                order = "<" if raw[1] else ">"
                sec, ns, size = struct.unpack_from(order+"iII", raw, 4)
                doubles = 4 + ((12 + size + 7) // 8) * 8
                if not size or ns >= NS or doubles + 37*8 != len(raw):
                    raise ValueError("Invalid sensor_msgs/Imu layout")
                stamps.append(sec*NS + ns)
                speed.append(math.hypot(*struct.unpack_from(order+"3d", raw, doubles+13*8)))
    if len(stamps) < 2 or np.any(np.diff(stamps) <= 0) or not np.isfinite(speed).all():
        raise ValueError("Missing, nonfinite or nonmonotonic Airy96 IMU data")
    return np.array(stamps, dtype=np.int64), np.array(speed)


def estimate(t_ns, speed, lidar, seed_ns, durations_ns=None):
    """Search around host receipt on a 2 ms grid. Validate a constant lag across time."""
    stamps, gyro = lidar
    t_ns, speed = np.asarray(t_ns, dtype=np.int64), np.asarray(speed)
    if len(t_ns) < 60 or np.any(np.diff(t_ns) <= 0):
        return None, "insufficient_or_nonmonotonic_samples"
    # Center in integer ns before interpolating. The same samples score every lag.
    seed_ns = round(seed_ns / STEP_NS) * STEP_NS
    t = ((t_ns - stamps[0]) + seed_ns) / NS
    ref = (stamps - stamps[0]) / NS
    half = np.zeros_like(t) if durations_ns is None else durations_ns / (2*NS)
    use = np.isfinite(speed) & (t-half >= 2) & (t+half <= ref[-1]-2)
    # Exclude samples whose search interval crosses a hole in the reference gyro.
    for i in np.flatnonzero(np.diff(ref) > .05):
        use &= (t+half < ref[i]-2) | (t-half > ref[i+1]+2)
    idx = np.flatnonzero(use)
    if len(idx) > 5000:
        idx = idx[np.linspace(0, len(idx)-1, 5000, dtype=int)]
    if len(idx) < 60:
        return None, "insufficient_overlap"
    t, speed, half = t[idx], speed[idx], half[idx]
    grid = np.arange(-1000, 1001) * STEP_NS
    # Video measures rotation over a frame interval. Compare with mean gyro
    # speed over that interval; the IMU-to-IMU comparison uses point samples.
    integral = np.r_[0., np.cumsum(np.diff(ref)*(gyro[:-1]+gyro[1:])/2)]

    def peak(mask):
        x, y = t[mask], speed[mask]
        if len(y) < 25 or np.std(y) < .05:
            return None
        y = (y-y.mean()) / np.linalg.norm(y-y.mean())
        scores = []
        for delta in grid / NS:
            if durations_ns is None:
                z = np.interp(x+delta, ref, gyro)
            else:
                h = half[mask]
                z = (np.interp(x+delta+h, ref, integral) -
                     np.interp(x+delta-h, ref, integral)) / (2*h)
            z -= z.mean()
            norm = np.linalg.norm(z)
            scores.append(np.dot(y, z)/norm if norm else 0.)
        best = int(np.argmax(scores))
        if best in (0, len(grid)-1) or scores[best] < .8:
            return None
        other = np.abs(grid-grid[best]) >= 100_000_000
        if scores[best] - np.max(np.asarray(scores)[other]) < .025:
            return None
        return int(grid[best]), scores[best]

    fit = peak(np.ones(len(t), dtype=bool))
    if fit is None:
        return None, "weak_or_ambiguous_motion"
    parts = np.array_split(np.arange(len(t)), 3)
    checks = [p[0] for part in parts if (p := peak(part)) is not None]
    if len(checks) < 2 or max(abs(d-fit[0]) for d in checks) > 20_000_000:
        return None, "inconsistent_or_insufficient_motion_windows"
    return seed_ns+fit[0], "motion_estimated"


def unproject(cv, pixels, camera, distortion, xi):
    xy = cv.undistortPoints(pixels.astype(float), camera, distortion).reshape(-1, 2)
    radius2 = np.sum(xy**2, axis=1)
    scale = (xi + np.sqrt(np.maximum(0, 1+(1-xi**2)*radius2))) / (1+radius2)
    return np.column_stack((scale[:, None]*xy, scale-xi))


def rotation_angle(cv, prev, image, mask, camera, distortion, xi):
    p = cv.goodFeaturesToTrack(prev, 160, .009, 6, mask=mask)
    if p is None or len(p) < 16:
        return np.nan
    opts = dict(winSize=(19, 19), maxLevel=3)
    q, ok, _ = cv.calcOpticalFlowPyrLK(prev, image, p, None, **opts)
    back, ok2, _ = cv.calcOpticalFlowPyrLK(image, prev, q, None, **opts)
    valid = (ok.ravel() > 0) & (ok2.ravel() > 0)
    valid &= np.linalg.norm((p-back).reshape(-1, 2), axis=1) < 1
    valid &= np.linalg.norm(q.reshape(-1, 2)-180, axis=1) < 145
    if valid.sum() < 11:
        return np.nan
    a = unproject(cv, p[valid], camera, distortion, xi)
    b = unproject(cv, q[valid], camera, distortion, xi)
    weights = np.ones(len(a))
    for _ in range(5):
        u, _, vh = np.linalg.svd((b*weights[:, None]).T @ a)
        u[:, -1] *= np.linalg.det(u @ vh)
        rotation = u @ vh
        weights = 1/np.maximum(.0015, np.linalg.norm(a @ rotation.T-b, axis=1))
    return np.linalg.norm(cv.Rodrigues(rotation)[0])


def video_angles(path, frame_count, calibration, lens):
    params = calibration["cam"+str(lens)]
    if (not params["intrinsics"] or not params["distortion"] or
            calibration["projection_model"] != "mei_brown_v3"):
        return None, "unavailable_intrinsics"
    try:
        import cv2 as cv
    except ImportError:
        return None, "missing_opencv"
    cv.setNumThreads(1)
    width, height = calibration["resolution_px"]
    sx, sy = 360/width, 360/height
    i, d = params["intrinsics"], params["distortion"]
    camera = np.array([[i["fx"]*sx, 0, (i["cx"]+.5)*sx-.5],
                       [0, i["fy"]*sy, (i["cy"]+.5)*sy-.5], [0, 0, 1]])
    distortion = np.array([d[k] for k in ("k1", "k2", "p1", "p2", "k3")])
    mask = np.zeros((360, 360), np.uint8)
    cv.circle(mask, (180, 180), 137, 255, -1)
    cmd = ["ffmpeg", "-nostdin", "-v", "error", "-threads", "3", "-i", str(path),
           "-map", "0:v:0", "-vf", "scale=360:360", "-pix_fmt", "gray",
           "-f", "rawvideo", "-vsync", "0", "pipe:1"]
    angles, prev = [], None
    with subprocess.Popen(cmd, stdout=subprocess.PIPE) as proc:
        try:
            for _ in range(frame_count):
                buf = proc.stdout.read(360*360)
                if len(buf) != 360*360:
                    raise ValueError(f"Short decoded video: {path.name}")
                image = np.frombuffer(buf, np.uint8).reshape(360, 360)
                if prev is not None:
                    angles.append(rotation_angle(cv, prev, image, mask, camera, distortion, i["xi"]))
                prev = image
            if proc.stdout.read(1) or proc.wait():
                raise ValueError(f"Invalid video timeline: {path.name}")
        finally:
            if proc.poll() is None:
                proc.kill()
    return np.asarray(angles), None


def lens_clock_map(path, rows, calibration, lens, lidar, start_airy_ns, imu_seed):
    camera_fields = ("camera_timestamp_ns", "candidate_camera_timestamp_ns")
    fields = [next((k for k in camera_fields if row[k]), None) for row in rows]
    matched = np.array([i for i, field in enumerate(fields) if field], dtype=np.intp)
    camera_times = np.array([int(rows[i][fields[i]]) for i in matched], dtype=np.int64)
    used_fields = [k for k in camera_fields if k in fields]
    angles, video_error = None, None

    def fit(indices, times, source_fields, seed):
        nonlocal angles, video_error
        # A rotation is between consecutive decoded frames. Across a missing
        # timestamp, its duration cannot be inferred from the next matched row.
        adjacent = np.diff(indices) == 1
        if seed is None:
            offset, status = None, "missing_clock_seed"
        elif adjacent.sum() < 60 or np.any(np.diff(times) <= 0):
            offset, status = None, "insufficient_or_nonmonotonic_frames"
        else:
            if angles is None and video_error is None:
                angles, video_error = video_angles(path, len(rows), calibration, lens)
            if video_error:
                offset, status = None, video_error
            else:
                duration = np.diff(times)[adjacent]
                midpoint = times[:-1][adjacent] + duration//2
                speed = angles[indices[:-1][adjacent]] / (duration/NS)
                offset, status = estimate(midpoint, speed, lidar, seed, duration)
        return {"source_fields": source_fields, "offset_ns": offset, "status": status}

    camera_seed = imu_seed
    if start_airy_ns is not None and len(matched):
        camera_seed = start_airy_ns - int(camera_times[0])
        if matched[0] != 0:
            camera_seed += int(rows[matched[0]]["pts_ns"]) - int(rows[0]["pts_ns"])
    if len(matched) == len(rows):
        return fit(matched, camera_times, used_fields, camera_seed)

    pts = np.array([int(row["pts_ns"]) for row in rows], dtype=np.int64)
    pts_seed = None if start_airy_ns is None else start_airy_ns - int(pts[0])
    primary = fit(np.arange(len(rows)), pts, ["pts_ns"], pts_seed)
    if len(matched):
        partial = fit(matched, camera_times, used_fields, camera_seed)
        partial.update(timestamped_frames=len(matched), total_frames=len(rows))
        primary["camera_time_mapping"] = partial
    return primary


def clock_comparison(streams):
    """Compare only offsets whose input is in the X3 device timestamp domain."""
    result = {}
    imu = streams["imu"]
    if imu["source_fields"] != ["camera_timestamp_ns"] or imu["offset_ns"] is None:
        return result
    for lens in ("cam0", "cam1"):
        mapping = streams[lens].get("camera_time_mapping", streams[lens])
        fields = mapping["source_fields"]
        if (fields and set(fields) <= {"camera_timestamp_ns", "candidate_camera_timestamp_ns"}
                and mapping["offset_ns"] is not None):
            result[lens] = {
                "camera_source_fields": fields,
                "effective_camera_minus_imu_offset_ns": mapping["offset_ns"] - imu["offset_ns"],
            }
    return result


def generate(session, destination=None):
    summary = json.loads((session/"recording_summary.json").read_text())
    if summary.get("archive_validation") != "pass" or summary["capture"]["airy96_clock"] != "sensor":
        raise ValueError("Requires a validated compact archive recorded in Airy96 sensor-clock mode")
    cam = session/"InstaX3"
    imu, frames = read_csv(cam/"imu.csv"), read_csv(cam/"frame.csv")
    if not imu or not frames or "record_type" in imu[0] or "timing_status" not in frames[0]:
        raise ValueError("Expected compact InstaX3 sample and frame CSVs")
    lidar = bag_gyro(session/"Airy96/rosbag")
    receipt = read_csv(session/"Airy96/timestamps.csv")
    lidar_minus_host = round(median(int(r["sensor_timestamp_ns"])-int(r["host_monotonic_ns"]) for r in receipt))
    units_known = "camera_timestamp_ns" in imu[0]
    imu_field = "camera_timestamp_ns" if units_known else "camera_timestamp_raw"
    streams = {}
    seed = None
    if units_known:
        samples, newest = {}, {}
        conflict = set()
        for r in imu:
            stamp = int(r[imu_field])
            axes = tuple(float(r[k]) for k in ("gx", "gy", "gz"))
            if samples.setdefault(stamp, axes) != axes:
                conflict.add(stamp)
            host = int(r["batch_callback_host_monotonic_ns"])
            newest[host] = max(newest.get(host, stamp), stamp)
        seed = lidar_minus_host + round(median(h-t for h, t in newest.items()))
        stamps = sorted(samples.keys()-conflict)
        if summary["imu_quality"].get("backward_batch_maxima", 0):
            fit = None, "nonmonotonic_batch_clock"
        else:
            fit = estimate(stamps, [math.hypot(*samples[t]) for t in stamps], lidar, seed)
    else:
        fit = None, "unknown_device_timestamp_unit"
    streams["imu"] = {"source_fields": [imu_field], "offset_ns": fit[0], "status": fit[1]}
    calibration = yaml.safe_load((session/"calibration.yaml").read_text())
    starts = [r["host_monotonic_ns"] for r in summary["capture"].get("camera_sdk_events", [])
              if r["call"] == "StartRecording" and r["step"] == "begin"]
    start_airy_ns = lidar_minus_host + starts[0] if starts else None
    for lens, code in enumerate(("00", "10")):
        rows = sorted((r for r in frames if r["lens_id"] == code), key=lambda r: int(r["frame_index"]))
        if [int(r["frame_index"]) for r in rows] != list(range(len(rows))) or not rows:
            raise ValueError(f"Invalid frame indices for lens {code}")
        video = cam/summary["camera"][f"lens{lens}"]["mp4"]
        print(f"Estimating cam{lens} clock offset from {video.name}", flush=True)
        streams[f"cam{lens}"] = lens_clock_map(video, rows, calibration, lens, lidar, start_airy_ns, seed)

    doc = {"model": "constant_offset", "formula": "airy96_ns = x3_ns + offset_ns",
           "airy96_range_ns": [int(lidar[0][0]), int(lidar[0][-1])], "streams": streams}
    doc["device_offset_comparison"] = clock_comparison(streams)
    doc["comparison_convention"] = ("effective_camera_minus_imu_offset_ns = camera_to_airy_offset_ns "
                                    "- imu_to_airy_offset_ns; excludes video PTS; exposure phase unverified")
    dest = destination if destination is not None else session/"x3_to_airy96.yaml"
    with tempfile.NamedTemporaryFile(mode="w", newline="", dir=dest.parent, delete=False) as out:
        tmp = Path(out.name)
        try:
            yaml.safe_dump(doc, out, sort_keys=False)
            out.flush()
            os.replace(tmp, dest)
        finally:
            tmp.unlink(missing_ok=True)
    print(dest)
    for name, stream in streams.items():
        for mapping in (stream, stream.get("camera_time_mapping")):
            if mapping is not None:
                offset = mapping["offset_ns"]
                value = f"{offset:+d} ns" if offset is not None else "unavailable"
                print(f"  {name} {', '.join(mapping['source_fields'])} to Airy96 = {value} ({mapping['status']})")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("--output", type=Path, help="Write the mapping to this file (default: session/x3_to_airy96.yaml)")
    try:
        args = parser.parse_args()
        generate(args.session.resolve(strict=True), args.output)
    except (OSError, ValueError, sqlite3.Error) as exc:
        sys.exit(str(exc))
