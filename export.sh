#!/usr/bin/env bash
set -eo pipefail

PROJ="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
source "$PROJ/tools/recorder/common.sh"

usage() {
    cat <<'EOF'
Usage:
  bash export.sh RAW_SESSION [NEW_ARCHIVE]        Remux, inspect, archive and estimate clock offsets offline
  bash export.sh --delete-from-camera SESSION    Delete one verified downloaded pair from its X3
  bash export.sh --clear-camera-insv              Permanently erase ALL existing camera INSVs, including unbacked ones
  bash export.sh --clock-map SESSION                Estimate X3 IMU and lens times on the Airy96 clock
  bash export.sh --resume-export SESSION          Retry the recorded X3 pair download
  bash export.sh --offline SESSION NEW_RESULTS    Analyze raw sensor data and timestamps
  bash export.sh --archive-copy ANALYZED NEW_DIR  Validate and export a compact archive on a new copy
EOF
}

case "${1:-}" in
    --delete-from-camera|--clear-camera-insv)
        if [[ $1 == --clear-camera-insv ]]; then
            [[ $# == 1 ]] || { usage; exit 2; }
        else
            [[ $# == 2 ]] || { usage; exit 2; }
        fi
        exec 9<"$ROOT"
        flock -n 9 || die 'Another recorder or export is running'
        build_x3
        if [[ $1 == --clear-camera-insv ]]; then
            exec "$BUILD/x3_transfer" clear-camera-insv
        fi
        exec "$PYTHON" "$TOOLS/clean_camera.py" "$BUILD/x3_transfer" "$2"
        ;;
    --clock-map)
        [[ $# == 2 ]] || { usage; exit 2; }
        exec "$PYTHON" "$TOOLS/clock_map.py" "$2"
        ;;
    --archive-copy)
        [[ $# == 3 ]] || { usage; exit 2; }
        "$PYTHON" "$TOOLS/archive_recording.py" --copy "$2" "$3"
        exec "$PYTHON" "$TOOLS/clock_map.py" "$3"
        ;;
    --offline)
        [[ $# == 3 ]] || { usage; exit 2; }
        pairing_options
        exec timeout -k 5 "$ANALYSIS_TIMEOUT" "$PYTHON" "$TOOLS/analyze_recording.py" "$2" --output "$3" "${PAIRING_ARGS[@]}"
        ;;
    --resume-export)
        [[ $# == 2 ]] || { usage; exit 2; }
        OUT="$(cd -- "$2" && pwd -P)" || die '录制目录不存在'
        ROOT="$(cd -- "$ROOT" && pwd -P)" || die '数据根目录不存在'
        [[ ${OUT%/*} == "$ROOT" && -f $OUT/InstaX3/camera_files_before.txt &&
           -s $OUT/InstaX3/card_capture/camera_files.txt ]] ||
            die '请选择数据根目录下有完整 SD 卡快照和录制确认的 V4.2 录制'
        exec 9<"$ROOT"
        flock -n 9 || die '上一次录制或导出尚未结束，请等原终端返回提示符'
        exec 8<"$OUT"
        flock -n 8 || die '录制目录正在使用'
        download_timeout
        build_x3
        echo "补导出已有 X3 视频：$OUT/InstaX3"
        "$PYTHON" "$TOOLS/export_pair.py" "$BUILD/x3_transfer" "$OUT/InstaX3" "$DOWNLOAD_TIMEOUT" --resume --download-only
        ;;
    -h|--help) usage ;;
    -*|'') usage >&2; exit 2 ;;
    *)
        [[ $# == 1 || $# == 2 ]] || { usage; exit 2; }
        OUT="$(cd -- "$1" && pwd -P)" || die "Missing raw session: $1"
        DEST=${2:-${OUT}_exported}
        exec 8<"$OUT"
        flock -ns 8 || die 'Capture or download is still running'
        if [[ -r /opt/ros/humble/setup.bash ]]; then source /opt/ros/humble/setup.bash; fi
        pairing_options
        download_timeout
        "$PYTHON" "$TOOLS/archive_recording.py" --process "$OUT" "$DEST" \
            --timeout "$ANALYSIS_TIMEOUT" --remux-timeout "$DOWNLOAD_TIMEOUT" --analysis-options "${PAIRING_ARGS[@]}"
        exec "$PYTHON" "$TOOLS/clock_map.py" "$DEST"
        ;;
esac
