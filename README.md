# Airy96 + Insta360 X3 recorder

Run these commands from the repository root on Pico. The recorder uses ROS 2 Humble, the X3 desktop SDK, and FFmpeg. Connect the Airy96 to its dedicated Ethernet interface and the X3 over USB in Android mode.

## Build

```bash
cd airy96-x3-recorder
source /opt/ros/humble/setup.bash
colcon --log-base ../build/log build --base-paths airy96/airy96_ros \
  --packages-select airy96_ros --build-base ../build/colcon \
  --install-base ../build/install --cmake-args -DCMAKE_BUILD_TYPE=Release
bash record.sh --build-only
```

The X3 binaries go under `../build/x3-recorder`. Set `SDK_ROOT` if your extracted SDK is outside Pico's standard `code/insta360-camera-sdk` layout. The recorder checks the incremental X3 build at startup. Set `AIRY96_SETUP` to use another ROS overlay.

## Record and export

```bash
export DATA_ROOT=/home/pi/Documents/data
session="$(date +%Y%m%d_%H%M%S)"
bash record.sh --record "$session" 20
```

Use a new session name. Recording saves the Airy96 bag and callback timestamps, X3 raw timing logs, both original INSVs, and the download manifest. See `Airy96/capture_status.json` for the capture and download status.

By default, after a successful capture and download, the recorder verifies both local INSVs using SDK byte counts, video packet scans and SHA-256 checksums. It then matches the connected X3 serial to the manifest, deletes the two recorded SD paths and confirms their removal. This happens before offline inspection. Append `--keep-on-camera` to the recording command to retain the SD copies.

After recording, run the full export on a processing host with ROS 2 Humble, FFmpeg, NumPy, PyYAML and OpenCV. The camera can be disconnected.

```bash
bash export.sh "$DATA_ROOT/$session"
```

The default destination is `${DATA_ROOT}/${session}_exported`. An optional second argument selects a new archive directory outside the raw session. Export remuxes both lenses to MP4, compares the decoded INSV and MP4 frame timestamps, inspects the IMU and lidar data, and validates a compact archive. The archive contains the original media, MP4s, bag, derived timing tables, calibration and `recording_summary.json`. Check `archive_validation`, `integrity` and `imu_continuity.status` in that summary. Clock estimation runs after archive validation and writes `x3_to_airy96.yaml`.

The inspection time limit defaults to 3600 seconds for both the full export and `--offline`. Set `RECORDER_ANALYSIS_TIMEOUT=7200` for a longer inspection. If inspection times out, the command returns 124 and the raw session remains available for another export.

To export several raw sessions in order, pass their folders after `--batch`. Each gets its own sibling `_exported` directory and clock map. The batch stops at the first error and preserves earlier exports.

```bash
bash export.sh --batch "$DATA_ROOT/20261218_173008" "$DATA_ROOT/20261218_173839"
```

### Other export commands

| Command | Input and output |
| --- | --- |
| `bash export.sh --delete-from-camera SESSION` | Delete the recorded pair after verifying the local INSVs in a raw session, or the archived INSVs and MP4s in a validated archive. Requires the matching X3. |
| `bash export.sh --clear-camera-insv` | Permanently erase every INSV in the connected X3's current listing, including sequences without a Pico backup. |
| `bash export.sh --resume-export SESSION` | Retry the X3 download using the saved file lists. For current recordings, verify the pair and apply the session's original card-deletion setting. Older recordings without this setting also remux on transfer. |
| `bash export.sh --offline RAW_SESSION NEW_RESULTS` | Decode the original INSVs, compare any existing MP4s, and write timing tables and `Airy96/recording_summary.json` in a new results directory. |
| `bash export.sh --archive-copy ANALYZED_SESSION NEW_ARCHIVE` | Validate and compact a copy of a complete analyzed capture with its original inputs and media, then estimate clock offsets. |
| `bash export.sh --clock-map ARCHIVE` | Regenerate `ARCHIVE/x3_to_airy96.yaml` from a validated compact archive recorded in Airy96 sensor-clock mode. |

### Mapping X3 timestamps to Airy96 sensor time

The clock map in the archive gives a per-stream offset estimate and status. The sidecar is separate from the archive's integrity manifest and can be regenerated from the source timestamps.

Read the entry for `imu`, `cam0` (lens 00), or `cam1` (lens 10). When the offset is available, take the first populated column in its ordered `source_fields` from `InstaX3/imu.csv` or `InstaX3/frame.csv` and compute `airy96_ns = x3_ns + offset_ns` using integers. Use estimates within the inclusive `airy96_range_ns` for this session. The model assumes equal clock rates; it does not measure drift. If any frame lacks a camera timestamp, the lens entry uses `pts_ns` for the whole video. When some frames have camera timestamps, the same entry includes a separate `camera_time_mapping`. Apply its `offset_ns` to the first populated column in its own `source_fields` on those rows. This fit uses rotations between adjacent timestamped frames. The `timestamped_frames` and `total_frames` counts describe coverage. Candidate and inherited timestamps retain the qualifications in the frame CSV’s `timing_status` column.

The `device_offset_comparison` section subtracts the IMU offset from each available camera-device offset. It excludes MP4 PTS. To save a check outside the archive, run `python tools/recorder/clock_map.py SESSION --output OUTPUT.yaml`.

For a camera–IMU offset comparison, use the lens mapping that lists camera timestamp columns and the IMU mapping for `camera_timestamp_ns`. A lens offset fitted to PTS includes the video's time origin.

The host monotonic receipt clocks and recording-start event give a coarse search center. The mapper searches ±2 seconds in 2 ms steps using Airy96 bag IMU angular speed as the reference. It fits the X3 gyro and each lens separately; each lens uses tracked image features, calibrated fisheye rays, and inter-frame rotations. A unit-rate offset must have a distinct motion correlation peak and agree to within 20 ms in at least two of three windows. This check measures consistency across the session. For motion-poor or ambiguous streams or missing OpenCV/calibration, `offset_ns` is null and `status` gives the reason. A long recording with changing clock offset may require a drift model. Frame times estimate bulk image motion.

Run the hardware-free checks with `/usr/bin/python3 tools/recorder/test_offline.py`.
