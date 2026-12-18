"""Hardware-free tests for V4.2 recording quality checks."""
import json
import os
import signal
import sqlite3
import struct
import subprocess
import sys
import tempfile
import time
import unittest
from contextlib import closing
from pathlib import Path
from unittest.mock import patch

from export_pair import invoke, run, select_pair
from imu_timing import process_imu
from insv_timing import MAGIC, camera_exposures, inspect_tail
from preview_mapping import assess_units, evaluate_assignments, monotone_match, sequence_candidates
from strict_pairing import join, validate_model


class CardCleanupTests(unittest.TestCase):
    def test_pair_must_match_both_local_hashes_and_download_camera(self):
        from archive_recording import info
        from clean_camera import verified_pair
        with tempfile.TemporaryDirectory() as tmp:
            session = Path(tmp)
            (session/"InstaX3").mkdir()
            report = {"archive_validation": "pass", "camera": {}, "outputs": {}}
            paths = []
            for i, lens in enumerate(("00", "10")):
                stem = "VID_20261216_011039_"+lens+"_088"
                remote = "/DCIM/Camera01/"+stem+".insv"
                paths.append(remote)
                for ext in (".insv", ".mp4"):
                    local = session/"InstaX3"/(stem+ext)
                    local.write_bytes(b"original media")
                    report["outputs"][str(local.relative_to(session))] = info(local)
                report["camera"][f"lens{i}"] = dict(insv=stem+".insv", mp4=stem+".mp4",
                    packet_validation={"status": "identical"}, download=dict(sd_path=remote,
                    camera_serial="testX3", sdk_return=True, progress_complete=True, status="measured"))
            summary = session/"recording_summary.json"
            summary.write_text(json.dumps(report))
            self.assertEqual(verified_pair(session), ("testX3", paths))
            local.write_bytes(b"modified media")
            with self.assertRaisesRegex(ValueError, "verification"):
                verified_pair(session)
            local.write_bytes(b"original media")
            report["camera"]["lens1"]["download"]["camera_serial"] = "anotherX3"
            summary.write_text(json.dumps(report))
            with self.assertRaisesRegex(ValueError, "serial"):
                verified_pair(session)
            report["archive_validation"] = "failed"
            summary.write_text(json.dumps(report))
            with self.assertRaisesRegex(ValueError, "validation"):
                verified_pair(session)


class OfflineInspectionTests(unittest.TestCase):
    def test_raw_lens_timelines_and_existing_mp4_checks(self):
        export = Path(__file__).resolve().parents[2]/"export.sh"
        with tempfile.TemporaryDirectory() as tmp:
            raw = Path(tmp)/"raw"
            camera = raw/"InstaX3"
            camera.mkdir(parents=True)
            (raw/"Airy96").mkdir()
            (camera/"imu_sdk_raw.csv").write_text(
                "batch_id,sample_index,batch_size,camera_timestamp_ns,host_monotonic_ns,ax,ay,az,gx,gy,gz\n"
                "0,0,1,1000,2000,0,0,0,0,0,0\n")
            for name in ("exposure_sdk_raw.csv", "preview_callbacks_raw.csv"):
                (camera/name).touch()
            lens0, lens1 = [camera/f"VID_20261216_011039_{lens}_088.insv" for lens in ("00", "10")]
            subprocess.run(["ffmpeg", "-nostdin", "-v", "error", "-f", "lavfi", "-i", "color=size=32x32",
                            "-frames:v", "2", "-c:v", "mpeg4", "-f", "mp4", str(lens0)], check=True)
            lens1.write_bytes(lens0.read_bytes())

            def inspect(name):
                dest = Path(tmp)/name
                subprocess.run(["bash", str(export), "--offline", str(raw), str(dest)], check=True)
                return json.loads((dest/"Airy96/recording_summary.json").read_text())

            report = inspect("originals")
            for lens in ("lens0", "lens1"):
                video = report["camera"][lens]
                self.assertEqual(video["video_status"], "measured")
                self.assertEqual(video["insv_video"]["frame_count"], 2)
                self.assertEqual(video["mp4_video"]["status"], "absent")
            self.assertEqual(list(camera.glob("*.mp4")), [])

            lens0.with_suffix(".mp4").write_bytes(lens0.read_bytes())
            lens1.with_suffix(".mp4").write_bytes(b"damaged MP4")
            report = inspect("existing_remuxes")
            self.assertEqual(report["camera"]["lens0"]["mp4_video"]["frame_count"], 2)
            self.assertEqual(report["camera"]["lens0"]["video_status"], "measured")
            self.assertNotEqual(report["camera"]["lens1"]["video_status"], "measured")
            self.assertTrue(any("lens1 video" in issue for issue in report["issues"]["integrity"]))


class TimingTests(unittest.TestCase):
    def test_ordered_matching_allows_drops_and_uses_each_row_once(self):
        x = [0, 30, 31, 64, 186, 216, 245]
        y = [10, 41, 75, 106, 196, 256]
        pairs = monotone_match(x, y, 1, 10, 4)
        self.assertEqual(pairs, [(0, 0), (2, 1), (3, 2), (4, 4), (6, 5)])

    def test_periodic_twenty_frame_aliases_are_retained(self):
        period = 33_000_000
        x = [{"raw": i*33, "host_ns": 10**12+i*period, "sequence": i}
             for i in range(190) if i not in (80, 81, 151)]
        y = [(i, 700_000_000+i*period) for i in range(210)]
        candidates, _ = sequence_candidates(x, y, 1_000_000, period, "insv_exposure")
        self.assertTrue(any(abs(a["offset_ns"]-b["offset_ns"]-20*period) < 1_000_000
                            for a in candidates for b in candidates))
        for i, candidate in enumerate(candidates):
            candidate["candidate_id"] = i
        pairs = {(s, l): candidates for s in (0, 1) for l in (0, 1)}
        self.assertEqual(evaluate_assignments(pairs, "ms")["mapping_status"], "ambiguous")
        self.assertEqual(assess_units({0: x, 1: x}, [period], {}, {})["unit"], "ms")

    def test_lens_identity_requires_two_independent_exposure_sequences(self):
        candidate = {"target": "insv_exposure", "packet_match_rate": .9, "frame_match_rate": .9,
                     "packet_coverage": .9, "frame_coverage": .9, "tolerance_ns": 1000,
                     "preview_reference_ns": 0, "target_at_reference_ns": 0, "a": 1.,
                     "drift_ppm": 0, "matched_shared_gaps": [[1, 1], [2, 2]], "candidate_id": "one"}
        other = {**candidate, "candidate_id": "two"}
        result = evaluate_assignments({(0, 1): [candidate], (1, 0): [other]}, "ms")
        self.assertEqual(result["stream_to_lens"], [1, 0])
        other["target"] = "relative_pts"
        result = evaluate_assignments({(0, 1): [candidate], (1, 0): [other]}, "ms")
        self.assertEqual(result["mapping_status"], "ambiguous")

    def test_batch_duplicates_conflicts_empty_ledger_and_gaps(self):
        def row(bid, i, size, ts, host, gx="0"):
            return dict(batch_id=bid, sample_index=i, batch_size=size, camera_timestamp_raw=ts,
                        host_monotonic_ns=host, ax="0", ay="0", az="0", gx=gx, gy="0", gz="0")
        base = 10**10
        rows = [row(0, 0, 3, 1, base), row(0, 1, 3, 1, base), row(0, 2, 3, 1, base, "1"),
                row(2, 0, 2, 102, base+101_000_000), row(3, 0, 1, 101, base+102_000_000)]
        ledger = [dict(batch_id=bid, batch_size=size, host_monotonic_ns=h)
                  for bid, size, h in ((0, 3, base), (1, 0, base+1), (2, 2, base+101_000_000),
                                       (3, 1, base+102_000_000))]
        outputs = {}
        report = process_imu(rows, ledger, lambda name, fields, data: outputs.update({name: list(data)}))
        expected = {"raw_records": 5, "retained_records": 4, "conflicting_timestamps": 1,
                    "identical_duplicates_removed": 1, "gaps_over_50ms": 1, "empty_batches": 1,
                    "complete_batches": 3, "incomplete_batches": 1, "backward_batch_maxima": 1}
        self.assertEqual({k: report[k] for k in expected}, expected)
        self.assertEqual(sum(row[-2] for row in outputs["imu.csv"]), 2)

    def test_strict_raw_imu_separates_callback_clock_and_traces_every_duplicate(self):
        def row(bid, i, t, gx="0"):
            return dict(batch_id=bid, sample_index=i, batch_size=2, camera_timestamp_raw=t,
                        ax="0", ay="0", az="0", gx=gx, gy="0", gz="0")
        rows = []
        ledger = []
        for bid in range(8):
            rows += [row(bid, 0, 1), row(bid, 1, 1+bid*1000)]
            ledger.append(dict(batch_id=bid, batch_size=2, batch_callback_host_monotonic_ns=10**10+bid*10**9))
        rows[3]["gx"] = "1"
        outputs = {}
        report = process_imu(rows, ledger, lambda name, fields, data: outputs.update({name: list(data)}), strict=True)
        self.assertEqual(report["device_unit"], "ms")
        self.assertFalse(report["unit_vendor_verified"])
        self.assertEqual(report["raw_records"], 16)
        self.assertEqual(report["identical_duplicates_removed"], 8)
        self.assertEqual(report["overlapping_batch_ranges"], 7)
        self.assertEqual(len(outputs["imu_duplicate_conflict_audit.csv"]), 8)
        self.assertEqual(outputs["imu.csv"][0][6], 10**10)
        self.assertEqual(outputs["imu.csv"][0][-1], 2)

    def test_exact_pairs_do_not_fill_near_times(self):
        as_row = lambda i, stamp: (i, stamp, stamp, True)
        matches = list(join(("a", "b"), [as_row(0, 50), as_row(1, 60), as_row(2, 60)],
                            [as_row(0, 51), as_row(1, 60)]))
        self.assertEqual([m[-2] for m in matches], ["unmatched", "matched", "matched"])
        self.assertEqual([m[-3] for m in matches], [None, "0", "0"])
        ambiguous = list(join(("a", "b"), [as_row(0, 50)], [as_row(1, 50), as_row(2, 50)]))
        self.assertEqual(ambiguous[0][-1], "ambiguous_target")

    def test_calibrated_pairing_never_rounds_residual_or_extrapolates(self):
        anchors = [(1000, 1001, "f0", "fit"), (3000, 3002, "f1", "fit"),
                   (5000, 5003, "f2", "fit"), (2000, 2002, "v0", "verify"),
                   (4000, 4002, "v1", "verify")]
        model, span, details = validate_model(anchors, 1, 1000)
        self.assertEqual(details["holdout_residuals_ns"], ["1/2", "-1/2"])
        matches = list(join(("a", "b"), [(0, 1000, 1000, True), (1, 2000, 2000, True)],
                            [(0, 2002, 2002, True)], model, span, 1))
        self.assertEqual(matches[0][-1], "outside_validation_window")
        self.assertEqual(matches[1][-3], "1/2")
        reject = list(join(("a", "b"), [(1, 2000, 2000, True)], [(0, 2012, 2012, True)], model, span, 1))
        self.assertEqual(reject[0][-3:], ("21/2", "unmatched", "outside_residual_limit"))
        with self.assertRaises(ValueError):
            validate_model(anchors[:-1]+[(4000, 4012, "v1", "verify")], 1, 1000)

    def test_download_groups_and_no_unconfirmed_lens(self):
        prefix = "/DCIM/Camera01/VID_20261214_232022_"
        pair = (prefix+"00_077.insv", prefix+"10_077.insv")
        old = (prefix+"00_076.insv", prefix+"10_076.insv")
        self.assertEqual(select_pair(old, old+pair, pair[:1]), pair)
        self.assertIsNone(select_pair((), pair, ()))
        self.assertIsNone(select_pair((), (pair[0],), pair))
        self.assertIsNone(select_pair((), pair+old, pair))
        self.assertIsNone(select_pair((), pair, pair+old))

    def test_download_stall_exits_before_global_timeout(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"video.insv"
            with (Path(tmp)/"export.log").open("w") as log:
                started = time.monotonic()
                rc = invoke([sys.executable, "-c", "import time; time.sleep(30)"],
                            10, log, progress=path, idle_seconds=.25)
            self.assertEqual(rc, 124)
            self.assertLess(time.monotonic()-started, 5)

    def test_download_growth_keeps_transfer_alive(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"video.insv"
            writer = ("import sys, time\n"
                      "with open(sys.argv[1], 'wb', buffering=0) as f:\n"
                      "    for _ in range(20):\n"
                      "        f.write(b'x')\n"
                      "        time.sleep(.05)\n")
            with (Path(tmp)/"export.log").open("w") as log:
                rc = invoke([sys.executable, "-c", writer, str(path)], 10, log,
                            progress=path, idle_seconds=.3)
            self.assertEqual(rc, 0)
            self.assertEqual(path.stat().st_size, 20)

    def test_resume_uses_saved_recording_pair_and_preserves_old_attempt(self):
        def fake_invoke(command, _seconds, _log, **_options):
            if command[1] == "download":
                self.assertIn(command[2], remote_pair)
                Path(command[3]).write_bytes(b"video")
                Path(command[4]).write_text(json.dumps({"sdk_return": True, "progress_complete": True,
                    "sdk_total_bytes": 5, "sdk_current_bytes": 5, "size_bytes": 5}))
            else:
                self.assertEqual(command[0], "ffmpeg")
                Path(command[-1]).write_bytes(b"mp4")
            return 0

        remote_pair = [f"/DCIM/Camera01/VID_20261215_193205_{lens}_078.insv" for lens in ("00", "10")]
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root/"card_capture").mkdir()
            (root/"card_capture"/"camera_files.txt").write_text("\n".join(remote_pair))
            (root/"camera_files_before.txt").touch()
            after = root/"camera_files_after.txt"
            after.write_text("\n".join(remote_pair))
            old = root/"transfer_attempts"/"lens00_attempt1"/Path(remote_pair[0]).name
            old.parent.mkdir(parents=True)
            old.touch()
            with patch("export_pair.invoke", side_effect=fake_invoke), patch("export_pair.verify_video", return_value={}):
                self.assertEqual(run("x3_transfer", root, 90, resume=True), 0)
                with self.assertRaisesRegex(ValueError, "已有导出文件"):
                    run("x3_transfer", root, 90, resume=True)
            self.assertEqual(old.stat().st_size, 0)
            self.assertEqual(after.read_text().splitlines(), remote_pair)
            self.assertEqual(len(list(root.glob("*.insv"))), 2)
            self.assertEqual(len(list(root.glob("*.mp4"))), 2)

    def test_file_local_exposure_and_no_companion_timestamp_inheritance(self):
        def varint(i):
            if i < 128:
                return bytes([i])
            return bytes([(i & 127) | 128]) + varint(i >> 7)

        def record(rid, fmt, data):
            return data + struct.pack("<BBI", fmt, rid, len(data))

        meta = varint(24*8) + varint(1000)
        exposure = b"".join(struct.pack("<qd", t, .01) for t in (1000, 34333, 67666))
        region = record(4, 0, exposure) + record(1, 1, meta)
        footer = bytes(32) + struct.pack("<II", len(region)+72, 3) + MAGIC
        with tempfile.TemporaryDirectory() as tmp:
            primary = Path(tmp)/"primary.insv"
            companion = Path(tmp)/"companion.insv"
            primary.write_bytes(struct.pack(">I4s", 8, b"free") + region + footer)
            companion.write_bytes(struct.pack(">I4s", 80, b"free") + bytes(72))
            info, records = inspect_tail(primary)
            self.assertEqual(info["extra_info_version"], 3)
            match, _, pairs = camera_exposures(records, [0, 33_333_333, 66_666_667])
            self.assertEqual(match["status"], "derived")
            self.assertEqual(pairs[0][0], 1_000_000)
            info, records = inspect_tail(companion)
            self.assertEqual((info["status"], records), ("unsupported", {}))


class ArchiveFrameTests(unittest.TestCase):
    def test_exposure_belongs_to_a_lens_and_estimated_times_stay_separate(self):
        from archive_recording import Tables, read_table, write_frames

        def frame(lens, index, **fields):
            return dict({"lens_id": lens, "frame_index": str(index), "record_type": "frame",
                         "pts_ns": str(index * 100), "camera_timestamp_ns": "", "exposure_s": "",
                         "match_status": "unmatched"}, **fields)

        frames = [
            frame("00", 0, match_status="estimated"),
            frame("10", 0),
            frame("10", 1, camera_timestamp_ns="500", exposure_s=".02", match_status="derived"),
            frame("10", 2),
            frame("00", 0, record_type="exposure_candidate", candidate_camera_timestamp_ns="400", exposure_s=".01"),
            frame("10", 0, record_type="inherited_candidate", candidate_camera_timestamp_ns="400"),
            frame("10", 1, record_type="inherited_candidate", candidate_camera_timestamp_ns="501"),
        ]
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            path = root/"preview_mapping_candidate_pairs.csv"
            path.write_text("candidate_id,lens_index,stream_index,frame_index,preview_timestamp_source,residual_ns,status\n")
            tables = Tables(root, {path.name: {}})
            write_frames(root, root, tables, {"preview": {"pairings": {}}}, frames)
            rows = list(read_table(root/"frame.csv"))
        self.assertEqual([(r["camera_timestamp_ns"], r["candidate_camera_timestamp_ns"], r["exposure_s"],
                           r["timing_status"]) for r in rows], [
            ("", "400", ".01", "estimated"), ("", "400", "", "inherited_candidate_unverified"),
            ("500", "", ".02", "derived"), ("", "", "", "unmatched")])


class MotionClockMapTests(unittest.TestCase):
    def test_device_offset_comparison_excludes_pts_only_and_missing_motion(self):
        from clock_map import clock_comparison
        imu = dict(source_fields=["camera_timestamp_ns"], offset_ns=8_977_434_000_000)
        pts = dict(source_fields=["pts_ns"], offset_ns=9_060_358_000_000)
        candidate = dict(source_fields=["candidate_camera_timestamp_ns"], offset_ns=8_978_444_000_000)
        streams = dict(imu=imu, cam0=dict(pts, camera_time_mapping=candidate), cam1=pts)
        self.assertEqual(clock_comparison(streams), {"cam0": {
            "camera_source_fields": ["candidate_camera_timestamp_ns"],
            "effective_camera_minus_imu_offset_ns": 1_010_000_000}})
        streams["cam0"] = dict(candidate, offset_ns=None)
        self.assertEqual(clock_comparison(streams), {})

    def test_partial_camera_timeline_uses_only_adjacent_matched_frames(self):
        import numpy as np
        from clock_map import lens_clock_map

        period, origin, start = 33_000_000, 81_000_000_000, 9_000_000_000_000
        rows = [dict(pts_ns=str(i*period), camera_timestamp_ns="",
                     candidate_camera_timestamp_ns=str(origin+i*period) if i not in (0, 40) else "")
                for i in range(90)]
        angles = np.arange(89, dtype=float)
        with patch("clock_map.video_angles", return_value=(angles, None)) as decode, \
                patch("clock_map.estimate", side_effect=[(start, "motion_estimated"),
                                                        (start-origin, "motion_estimated")]) as estimate:
            mapping = lens_clock_map(None, rows, {}, 0, None, start, None)
        decode.assert_called_once()
        self.assertEqual(mapping["source_fields"], ["pts_ns"])
        self.assertEqual(mapping["offset_ns"], start)
        self.assertEqual(mapping["camera_time_mapping"], dict(
            source_fields=["candidate_camera_timestamp_ns"], offset_ns=start-origin,
            status="motion_estimated", timestamped_frames=88, total_frames=90))
        primary, partial = estimate.call_args_list
        self.assertEqual(primary.args[3], start)
        self.assertEqual(partial.args[3], start-origin)
        keep = np.delete(np.arange(89), [0, 39, 40])
        np.testing.assert_array_equal(partial.args[0], origin+keep*period+period//2)
        np.testing.assert_allclose(partial.args[1], angles[keep]/(period/1e9))
        np.testing.assert_array_equal(partial.args[4], np.full(len(keep), period))

    def test_offset_sign_and_unobservable_lags(self):
        import numpy as np
        from clock_map import estimate

        ticks = np.arange(2400, dtype=np.int64)*5_000_000
        origin = 1_797_000_000_000_000_000
        ref = ticks + origin
        # A nonrepeating trace sampled on a second clock, then two traces
        # for which a physical offset cannot be selected.
        random = np.random.default_rng(741)
        motion = np.convolve(random.random(len(ticks)), np.ones(8)/8, mode="same")
        idx = np.arange(300, 2100, 3)
        shift = 40_000_000_000
        seed = shift + 80_000_000
        def fit(trace):
            return estimate(ref[idx]-shift, trace[idx], (ref, trace), seed)
        self.assertEqual(fit(motion), (shift, "motion_estimated"))
        self.assertIsNone(fit(np.ones(len(ticks)))[0])
        self.assertIsNone(fit(np.sin(ticks/1e9 * 2*np.pi))[0])


class AiryClockTests(unittest.TestCase):
    def merge(self, points_unix, imu_unix, required):
        from analyze_recording import analyze_lidar
        from archive_recording import Tables, merge_airy
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            a = root/"Airy96"
            a.mkdir()
            raw = a/"airy96_host_time_raw.csv"
            raw.write_text("stream,header_sec,header_nanosec,host_monotonic_ns" +
                           (",host_unix_ns" if points_unix is not None else "") + "\n" +
                           "points,5,6,100" + (","+points_unix if points_unix is not None else "") + "\n" +
                           "imu,7,8,200" + (","+imu_unix if imu_unix is not None else "") + "\n")
            # Exercise the real driver CSV analysis without opening a bag or starting ROS.
            lidar = analyze_lidar(a, a, lambda *_: None)
            report = {"lidar": lidar, "capture": {"airy96_host_unix_required": required}}
            for stream in ("points", "imu"):
                (a/f"{stream}_timestamps.csv").write_text(
                    "index,lidar_timestamp_ns,bag_timestamp_ns\n0,5000000006,1797353700000000001\n")
            tables = Tables(root, {str(p.relative_to(root)): {} for p in a.glob("*.csv")})
            rows = merge_airy(a, tables, report, {"/points": 1, "/imu": 1})
            return rows, lidar["driver_host_time"]

    def test_dual_clocks_keep_integer_precision(self):
        values = {"points": "1797353700000000123", "imu": "1797353700000000456"}
        rows, stats = self.merge(values["points"], values["imu"], True)
        self.assertEqual(rows, [dict(sensor_timestamp_ns=7000000008, host_monotonic_ns=200,
                                     host_unix_ns=values["imu"])])
        self.assertEqual(stats["imu"]["host_unix_rows"], 1)

    def test_legacy_without_unix_stays_blank(self):
        rows, stats = self.merge(None, None, False)
        self.assertTrue(all(r["host_unix_ns"] == "" for r in rows))
        self.assertEqual(stats["points"]["host_unix_status"], "unavailable")

    def test_reject_missing_or_invalid_callback_clocks(self):
        for values in ((None, None, True), ("1797353700000000123", "", False), ("0", "1", True)):
            with self.subTest(values=values), self.assertRaises(ValueError):
                self.merge(*values)


@unittest.skipUnless(os.environ.get("RECORDER_TEST_ROS") == "1", "requires isolated ROS 2 Humble")
class RosHwFreeTests(unittest.TestCase):
    def test_exact_qos_file_receives_both_required_topics(self):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu, PointCloud2

        config = Path(__file__).resolve().parents[2]/"airy96/airy96_ros/config/record_qos.yaml"
        with tempfile.TemporaryDirectory() as tmp:
            bag = Path(tmp)/"rosbag"
            rclpy.init()
            node = rclpy.create_node("recorder_v42_test_publisher")
            pubs = [node.create_publisher(msg, name, qos_profile_sensor_data)
                    for msg, name in ((PointCloud2, "/points"), (Imu, "/imu"))]
            log_path = Path(tmp)/"bag.log"
            try:
                with log_path.open("w") as log:
                    proc = subprocess.Popen(["ros2", "bag", "record", "-s", "sqlite3", "-o", str(bag),
                                             "--qos-profile-overrides-path", str(config), "/points", "/imu"],
                                            stdout=log, stderr=log)
                    try:
                        deadline = time.monotonic()+12
                        while not all(p.get_subscription_count() for p in pubs):
                            if proc.poll() is not None or time.monotonic() >= deadline:
                                self.fail(log_path.read_text())
                            rclpy.spin_once(node, timeout_sec=.05)
                        for _ in range(20):
                            for pub, message in zip(pubs, (PointCloud2(), Imu())):
                                pub.publish(message)
                            rclpy.spin_once(node, timeout_sec=.03)
                        time.sleep(.3)
                    finally:
                        if proc.poll() is None:
                            proc.send_signal(signal.SIGINT)
                            try:
                                proc.wait(timeout=8)
                            except subprocess.TimeoutExpired:
                                proc.kill()
                                proc.wait()
                self.assertEqual(proc.returncode, 0, log_path.read_text())
                self.assertTrue((bag/"metadata.yaml").is_file(), log_path.read_text())
                with closing(sqlite3.connect(bag/"rosbag_0.db3")) as con:
                    rows = con.execute("SELECT name, COUNT(*) FROM topics JOIN messages "
                                       "ON topics.id=messages.topic_id GROUP BY name")
                    self.assertEqual(dict(rows), {"/points": 20, "/imu": 20})
                print("ROS2 Humble rosbag synthetic check: /points=20 /imu=20")
            finally:
                node.destroy_node()
                rclpy.shutdown()


if __name__ == "__main__":
    unittest.main(verbosity=2)
