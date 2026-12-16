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
bash record.sh --record "$(date +%Y%m%d_%H%M%S)" 20
```

Use a new session name. A successful run writes the Airy96 bag and IMU callback timestamps, both original INSVs and remuxed MP4s, X3 frame and IMU tables, calibration, and a recording summary. Check `archive_validation`, `integrity`, and `imu_continuity.status` in the summary.

Timestamp inspection decodes both INSVs and both MP4s. The default time limit for this step is 3600 seconds in both `record.sh` and `export.sh --offline`. For a longer capture, set `export RECORDER_ANALYSIS_TIMEOUT=7200` before starting. Exit code 124 from inspection leaves the raw capture on disk and skips clock estimation.

By default, after archive validation, the recorder checks the SHA-256 of both Pico INSVs and MP4s, matches the connected X3 serial to the download evidence, and deletes the two recorded SD paths. It checks the card listing after deletion. Append `--keep-on-camera` to the recording command to keep both copies. A failed archive leaves the camera pair available.

For an existing session, `export.sh` provides these operations:

| Command | Input and output |
| --- | --- |
| `bash export.sh --delete-from-camera SESSION` | Retry deletion of a validated pair. Requires download evidence with the X3 serial. |
| `bash export.sh --clear-camera-insv` | Permanently erase every INSV in the connected X3's current listing, including sequences without a Pico backup. |
| `bash export.sh --resume-export SESSION` | Retry X3 card transfer and MP4 remux using that session's saved file lists. Requires the connected X3 and an unpublished pair. |
| `bash export.sh --offline RAW_SESSION NEW_RESULTS` | Read a raw capture and write timing analysis into a new results directory. |
| `bash export.sh --archive-copy ANALYZED_SESSION NEW_ARCHIVE` | Validate and compact a copy of a complete analyzed capture with its original inputs and media. |
| `bash export.sh --clock-map SESSION` | Generate or replace `SESSION/x3_to_airy96.yaml` with one clock offset per X3 stream. |

### Mapping X3 timestamps to Airy96 sensor time

`record.sh` and `export.sh --archive-copy` run the clock mapper after the archive passes validation. Install `python3-numpy`, `python3-yaml`, `python3-opencv`, and `ffmpeg` on the processing host. The sidecar is separate from the archive's integrity manifest and can be regenerated. The source timestamps are preserved.

Read the entry for `imu`, `cam0` (lens 00), or `cam1` (lens 10). When the offset is available, take the first populated column in its ordered `source_fields` from `InstaX3/imu.csv` or `InstaX3/frame.csv` and compute `airy96_ns = x3_ns + offset_ns` using integers. Use estimates within the inclusive `airy96_range_ns` for this session. The model assumes equal clock rates; it does not measure drift. If a lens lacks a complete camera timeline, the mapper fits that lens's PTS directly.

The host monotonic receipt clocks and recording-start event give a coarse search center. The mapper searches ±2 seconds in 2 ms steps using Airy96 bag IMU angular speed as the reference. It fits the X3 gyro and each lens separately; each lens uses tracked image features, calibrated fisheye rays, and inter-frame rotations. A unit-rate offset must have a distinct motion correlation peak and agree to within 20 ms in at least two of three windows. This check measures consistency across the session. For motion-poor or ambiguous streams or missing OpenCV/calibration, `offset_ns` is null and `status` gives the reason. A long recording with changing clock offset may require a drift model. Frame times estimate bulk image motion.

Run the hardware-free checks with `/usr/bin/python3 tools/recorder/test_offline.py`.
