# Airy96 + Insta360 X3 recorder

Run these commands from the repository root on Pico. The recorder uses ROS 2 Humble, the X3 desktop SDK, and FFmpeg. Connect the Airy96 to its dedicated Ethernet interface and the X3 over USB in Android mode.

## Build

```bash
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
bash record.sh --record "smoke_$(date +%Y%m%d_%H%M%S)" 20
```

Use a new session name. A successful run writes the Airy96 bag and IMU callback timestamps, both original INSVs and remuxed MP4s, X3 frame and IMU tables, calibration, and a recording summary. Check `archive_validation`, `integrity`, and `imu_continuity.status` in the summary.

For an existing session, `export.sh` provides three operations:

| Command | Input and output |
| --- | --- |
| `bash export.sh --resume-export SESSION` | Retry X3 card transfer and MP4 remux using that session's saved file lists. Requires the connected X3 and an unpublished pair. |
| `bash export.sh --offline RAW_SESSION NEW_RESULTS` | Read a raw capture and write timing analysis into a new results directory. |
| `bash export.sh --archive-copy ANALYZED_SESSION NEW_ARCHIVE` | Validate and compact a copy of a complete analyzed capture with its original inputs and media. |

Run the hardware-free checks with `/usr/bin/python3 tools/recorder/test_offline.py`.
