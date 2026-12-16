TOOLS="$PROJ/tools/recorder"
ROOT="${DATA_ROOT:-/home/pi/Documents/data}"
SDK_ROOT="${SDK_ROOT:-$PROJ/../../insta360-camera-sdk/CameraSDK-2.2.4-20261104_140905-linux-x86_64}"
BUILD="${X3_BUILD_DIR:-$PROJ/../build/x3-recorder}"
PYTHON=${PYTHON:-/usr/bin/python3}
die() { echo "错误：$*" >&2; exit 1; }

build_x3() (
    set -e
    mkdir -p -- "$BUILD"
    exec 8<"$BUILD"
    flock 8
    cmake -S "$TOOLS" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release \
        -UINSTA360_INCLUDE_DIR -UINSTA360_CAMERA_LIBRARY -DINSTA360_SDK_ROOT="$SDK_ROOT"
    cmake --build "$BUILD" --parallel
)

download_timeout() {
    DOWNLOAD_TIMEOUT="${X3_DOWNLOAD_TIMEOUT:-900}"
    [[ $DOWNLOAD_TIMEOUT =~ ^[1-9][0-9]{0,8}$ ]] || die 'X3_DOWNLOAD_TIMEOUT 必须是正整数'
}

pairing_options() {
    ANALYSIS_TIMEOUT="${RECORDER_ANALYSIS_TIMEOUT:-3600}"
    [[ $ANALYSIS_TIMEOUT =~ ^[1-9][0-9]{0,8}$ ]] || die 'RECORDER_ANALYSIS_TIMEOUT 必须是正整数'
    PAIRING_ARGS=(--pairing-mode "${PAIRING_MODE:-EXACT}")
    case "${PAIRING_MODE:-EXACT}" in
        EXACT) ;;
        CALIBRATED)
            [[ ${MAX_RESIDUAL_NS:-} =~ ^[1-9][0-9]{0,13}$ ]] || die 'CALIBRATED 要求显式设置 MAX_RESIDUAL_NS'
            [[ -f ${CLOCK_ANCHORS:-} ]] || die 'CALIBRATED 要求设置独立事件 CSV 的 CLOCK_ANCHORS'
            PAIRING_ARGS+=(--max-residual-ns "$MAX_RESIDUAL_NS" --clock-anchors "$CLOCK_ANCHORS")
            ;;
        *) die 'PAIRING_MODE 必须是 EXACT 或 CALIBRATED' ;;
    esac
}
