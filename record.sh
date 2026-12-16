#!/usr/bin/env bash
set -eo pipefail

PROJ="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
source "$PROJ/tools/recorder/common.sh"

usage() { echo 'Usage: bash record.sh [--record NAME SECONDS [--keep-on-camera | --delete-from-camera] | --build-only]'; }

DELETE_FROM_CAMERA=1
case "${!#}" in
    --keep-on-camera) DELETE_FROM_CAMERA=0; set -- "${@:1:$#-1}" ;;
    --delete-from-camera) set -- "${@:1:$#-1}" ;;
esac

case "${1:-}" in
    --build-only)
        [[ $# == 1 ]] || { usage; exit 2; }
        build_x3
        exit
        ;;
    -h|--help) usage; exit ;;
    --record)
        [[ $# == 3 ]] || { usage; exit 2; }
        NAME=$2
        SECS=$3
        ;;
    '')
        read -rp '文件夹名：' NAME
        read -rp '录制秒数 [20]：' SECS
        SECS=${SECS:-20}
        ;;
    *) usage; exit 2 ;;
esac
[[ $NAME =~ ^[[:alnum:]_-][[:alnum:]_.-]*$ ]] || die '录制名必须是单层目录名'
[[ $SECS =~ ^[1-9][0-9]{0,8}$ ]] || die '秒数必须是正整数'
[[ -d $ROOT && ! -L $ROOT ]] || die "数据根目录不存在或是符号链接：$ROOT"
OUT="$ROOT/$NAME"
[[ ! -e $OUT && ! -L $OUT ]] || die "录制目录已存在：$OUT"
if [[ $# == 0 ]]; then
    echo "将在 $OUT 录制 $SECS 秒"
    read -rp '确认开始？[y/N] ' REPLY
    [[ $REPLY == [yY] ]] || exit 0
fi

pairing_options
[[ -r $TOOLS/archive_recording.py && -s $TOOLS/x3_reference.yaml ]] || die '缺少归档程序或标定参考文件'
for cmd in ip timeout lsusb ffprobe ffmpeg flock; do
    command -v "$cmd" >/dev/null || die "缺少 $cmd"
done
exec 9<"$ROOT"
flock -n 9 || die '另一个录制任务正在运行'
SETUP="${AIRY96_SETUP:-$PROJ/../build/install/setup.bash}"
[[ -r $SETUP ]] || die "缺少 Airy96 ROS 环境：$SETUP"
source /opt/ros/humble/setup.bash
source "$SETUP"
set -eo pipefail
LIDAR="$(ros2 pkg prefix airy96_ros)/lib/airy96_ros/airy96_node"
PARAMS="$PROJ/airy96/airy96_ros/config/airy96.yaml"
QOS="$PROJ/airy96/airy96_ros/config/record_qos.yaml"
[[ -x $LIDAR && -s $PARAMS && -s $QOS ]] || die '缺少 Airy96 可执行程序、参数或 QoS 配置'
grep -aFq 'header_nanosec,host_monotonic_ns,host_unix_ns' "$LIDAR" ||
    die "Airy96 节点不支持回调 Unix 时间，请检查 airy96_ros 构建和加载路径：$LIDAR"
grep -Eq '^[[:space:]]*imu_port:[[:space:]]*7799([[:space:]]*(#.*)?)?$' "$PARAMS" || die '请确认 IMU 端口配置'
"$PYTHON" -c 'import rclpy, sensor_msgs, yaml' || die '缺少 ROS Humble Python 依赖'
build_x3

LIDAR_IP="${LIDAR_IP:-192.168.1.200}"
HOST_CIDR="${LIDAR_HOST_CIDR:-${LIDAR_IP%.*}.102/24}"
LIDAR_IF="${LIDAR_IF:-}"
IP_ADDED=0
download_timeout
"$PYTHON" - "$LIDAR_IP" "$HOST_CIDR" <<'PY_IP' || die '雷达地址与本机网段配置不合法'
import ipaddress
import sys
sensor, host = ipaddress.IPv4Address(sys.argv[1]), ipaddress.IPv4Interface(sys.argv[2])
if (sensor not in host.network or sensor in (host.ip, host.network.network_address, host.network.broadcast_address)
        or not (1 <= host.network.prefixlen <= 30)
        or host.ip in (host.network.network_address, host.network.broadcast_address)):
    raise SystemExit(1)
PY_IP

release_network() {
    if [[ $IP_ADDED == 1 ]]; then
        sudo -n ip address del "$HOST_CIDR" dev "$LIDAR_IF" ||
            echo "请检查临时雷达地址是否仍在 $LIDAR_IF 上" >&2
    fi
}
direct_route() {
    local route
    route=$(ip -4 route get "$LIDAR_IP" | head -1) || return 1
    [[ $route != *' via '* && " $route " == *" dev $LIDAR_IF "* &&
       " $route " == *" src ${HOST_CIDR%/*} "* ]]
}
wired() {
    [[ -e /sys/class/net/$1/device && ! -d /sys/class/net/$1/wireless &&
       ! -e /sys/class/net/$1/phy80211 && ! -e /sys/class/net/$1/master &&
       $(cat "/sys/class/net/$1/type" 2>/dev/null) == 1 &&
       $(cat "/sys/class/net/$1/carrier" 2>/dev/null) == 1 ]]
}

configure_network() {
    local candidate peer management_route="" ipv6_default ipv4_default
    local -a matches=()
    mapfile -t matches < <(ip -o -4 address show | awk -v address="$HOST_CIDR" -v dev="$LIDAR_IF" \
        '$4 == address && (dev == "" || $2 == dev) {print $2}')
    if (( ${#matches[@]} > 1 )); then die '多个接口包含相同雷达地址，请指定 LIDAR_IF'; fi
    if (( ${#matches[@]} == 1 )); then
        LIDAR_IF=${matches[0]}
        wired "$LIDAR_IF" && direct_route || die '现有雷达地址、链路或直连路由不匹配'
        return 0
    fi

    if [[ -n ${SSH_CONNECTION:-} ]]; then
        read -r peer _ <<< "$SSH_CONNECTION"
        management_route=$(ip route get "$peer") || die '无法确认 SSH 管理路由，请先在工控机配置专用雷达网口'
        "$PYTHON" - "$peer" "$HOST_CIDR" <<'PY_SSH' || die '雷达网段与 SSH 对端冲突，拒绝自动配置'
import ipaddress
import sys
raise SystemExit(int(ipaddress.ip_address(sys.argv[1].split("%", 1)[0]) in
                     ipaddress.ip_interface(sys.argv[2]).network))
PY_SSH
    fi
    ipv4_default=$(ip -4 route show default)
    ipv6_default=$(ip -6 route show default)
    matches=()
    for candidate in /sys/class/net/*; do
        candidate=${candidate##*/}
        [[ -z $LIDAR_IF || $candidate == "$LIDAR_IF" ]] || continue
        wired "$candidate" || continue
        [[ " $management_route " != *" dev $candidate "* && " $ipv4_default " != *" dev $candidate "* &&
           " $ipv6_default " != *" dev $candidate "* ]] || continue
        [[ -z $(ip -o -4 address show dev "$candidate") &&
           -z $(ip -o -6 address show dev "$candidate" scope global) ]] || continue
        matches+=("$candidate")
    done
    (( ${#matches[@]} == 1 )) || die '无法唯一识别空闲且有链路的专用雷达网口'
    LIDAR_IF=${matches[0]}
    sudo -n ip address add "$HOST_CIDR" dev "$LIDAR_IF" ||
        die "请在工控机为专用雷达网口 $LIDAR_IF 配置 $HOST_CIDR"
    IP_ADDED=1
    direct_route || die '临时雷达地址没有形成期望的直连路由'
}
trap release_network EXIT
configure_network
echo "Airy96 专用网口 $LIDAR_IF，主机地址 $HOST_CIDR"
lsusb -d 2e1a:0002 >/dev/null || die '系统未检测到 Insta360 X3 USB 设备'
mkdir -- "$OUT"
AIRY="$OUT/Airy96"
X3="$OUT/InstaX3"
mkdir -- "$AIRY" "$X3"

LIDAR_PID= BAG_PID= CAMERA_PID= EXPORT_PID= ANALYSIS_PID=
ARCHIVE_MARKER="$(mktemp "$AIRY/.new-capture.XXXXXXXXXX")"
printf '%s\n' "$$" > "$ARCHIVE_MARKER"
CAPTURE_STATUS=incomplete
PHASE=preflight
EXPORT_RC=
STOP_RC=0
stop_child() {
    local pid=$1 signal=$2 waited
    [[ -n $pid ]] || return 0
    kill -"$signal" "$pid" 2>/dev/null || true
    for waited in {1..100}; do
        kill -0 "$pid" 2>/dev/null || break
        sleep .1
    done
    if kill -0 "$pid" 2>/dev/null; then
        kill -TERM "$pid" 2>/dev/null || true
        sleep 1
    fi
    if kill -0 "$pid" 2>/dev/null; then
        kill -KILL "$pid" 2>/dev/null || true
        STOP_RC=1
    fi
    wait "$pid" 2>/dev/null || true
}

organize() {
    local card="$X3/card_capture" path
    # Preserve the raw SDK IMU CSV before analyze_recording.py transforms it.
    if [[ ! -s $X3/imu_sample_raw.csv && -d $card ]]; then
        if [[ -s $card/imu.csv ]]; then
            mv -- "$card/imu.csv" "$X3/imu_sample_raw.csv"
        else
            local -a candidates=()
            while IFS= read -r -d '' path; do candidates+=("$path"); done \
                < <(find "$card" -maxdepth 4 -type f -name 'imu.csv' -print0)
            if (( ${#candidates[@]} == 1 )); then
                mv -- "${candidates[0]}" "$X3/imu_sample_raw.csv"
            elif (( ${#candidates[@]} > 1 )); then
                echo '警告：card_capture 中发现多个 imu.csv，拒绝猜测原始 IMU 文件' >&2
            fi
        fi
    fi
    for path in preview_packets.csv preview_video.bin; do
        if [[ -f $card/InstaX3/$path && ! -e $X3/$path ]]; then
            mv -- "$card/InstaX3/$path" "$X3/$path"
        fi
    done
}

finish() {
    local rc=$?
    trap - EXIT
    trap '' INT TERM
    set +e
    stop_child "$CAMERA_PID" TERM
    stop_child "$LIDAR_PID" INT
    stop_child "$BAG_PID" INT
    stop_child "$EXPORT_PID" TERM
    stop_child "$ANALYSIS_PID" TERM
    organize || rc=1
    "$PYTHON" - "$AIRY/capture_status.json" "$CAPTURE_STATUS" "$PHASE" "$rc" "$EXPORT_RC" "$STOP_RC" "$PARAMS" "$SECS" <<'PY'
import json, sys
from pathlib import Path
from yaml import safe_load
path, recording, stage, rc, export_rc, stop_rc, params, seconds = sys.argv[1:]
clock = safe_load(Path(params).read_text())["airy96"]["ros__parameters"].get("clock")
out = Path(path); tmp = out.with_suffix('.tmp')
tmp.write_text(json.dumps({"recording_status": recording, "last_stage": stage,
    "exit_code": int(rc), "export_exit_code": int(export_rc) if export_rc else None,
    "forced_child_stop": bool(int(stop_rc)), "airy96_clock": clock, "airy96_host_unix_required": True,
    "requested_seconds": int(seconds), "recorder_version": "4.4-async-callback-continuity",
    "start_mode": "Airy96 warm-up followed by X3 SDK command"}, indent=2)+"\n")
tmp.replace(out)
PY
    [[ $? == 0 ]] || rc=1
    if [[ ! -s $AIRY/recording_summary.json ]]; then
        echo '正在检查录制文件和时间戳，分析结果将写入 recording_summary.json'
        timeout -k 5 "$ANALYSIS_TIMEOUT" "$PYTHON" "$TOOLS/analyze_recording.py" "$OUT" \
            --live "${PAIRING_ARGS[@]}" &
        ANALYSIS_PID=$!
        wait "$ANALYSIS_PID"
        local analysis_rc=$?
        if [[ $analysis_rc == 124 || $analysis_rc == 137 ]]; then
            echo '时间戳分析超时，原始采集文件已保留' >&2
        fi
        printf '%s\n' "$analysis_rc" > "$AIRY/analysis_exit_code.txt"
        [[ $rc != 0 ]] || rc=$analysis_rc
    else
        echo '本次录制目录出现已有分析报告，拒绝清理' >&2
        rc=1
    fi
    "$PYTHON" "$TOOLS/archive_recording.py" --new-capture "$ARCHIVE_MARKER" --exit-code "$rc"
    local archive_rc=$?
    [[ $rc != 0 ]] || rc=$archive_rc
    release_network
    if [[ $rc == 0 ]]; then
        if [[ $DELETE_FROM_CAMERA == 1 ]]; then
            "$PYTHON" "$TOOLS/clean_camera.py" "$BUILD/x3_transfer" "$OUT" || {
                rc=$?
                echo "Archive saved. Retry card cleanup: bash export.sh --delete-from-camera '$OUT'" >&2
            }
        fi
        "$PYTHON" "$TOOLS/clock_map.py" "$OUT" || {
            rc=$?
            echo "Archive saved. Retry clock mapping with: bash export.sh --clock-map '$OUT'" >&2
        }
    fi
    echo "录制目录 $OUT"
    exit "$rc"
}
trap finish EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

echo '雷达链路与直连路由已确认，正在读取 X3 SD 卡文件列表'
for attempt in {1..5}; do
    if timeout -k 5 20 "$BUILD/x3_transfer" list "$X3/camera_files_before.tmp" >>"$X3/export.log" 2>&1; then
        mv -- "$X3/camera_files_before.tmp" "$X3/camera_files_before.txt"
        break
    fi
    echo "X3 文件列表读取失败（$attempt/5），正在重试"
    sleep 2
done
[[ -f $X3/camera_files_before.txt ]] || die '未获得 SD 卡初始文件列表'

PHASE=recording
echo '正在等待 rosbag 订阅 /points 和 /imu'
ros2 bag record -s sqlite3 -o "$AIRY/rosbag" --qos-profile-overrides-path "$QOS" /points /imu >"$AIRY/bag.log" 2>&1 9>&- &
BAG_PID=$!
"$LIDAR" --ros-args --params-file "$PARAMS" -p "host_time_csv:=$AIRY/airy96_host_time_raw.csv" >"$AIRY/lidar.log" 2>&1 9>&- &
LIDAR_PID=$!
subscribed() {
    grep -qF "Subscribed to topic '/points'" "$AIRY/bag.log" &&
    grep -qF "Subscribed to topic '/imu'" "$AIRY/bag.log" &&
    grep -q '^points,' "$AIRY/airy96_host_time_raw.csv" 2>/dev/null &&
    grep -q '^imu,' "$AIRY/airy96_host_time_raw.csv" 2>/dev/null
}
for attempt in {1..150}; do
    kill -0 "$BAG_PID" && kill -0 "$LIDAR_PID" || die 'Airy96 或 rosbag 提前退出，请检查日志'
    subscribed && break
    sleep .1
done
subscribed || die 'rosbag 未订阅双话题或驱动未收到点云和 IMU 数据，请检查日志'
echo "双话题已订阅，正在启动 X3 并录制 $SECS 秒"
X3_TIMING_LOG_DIR="$X3" X3_TIMING_LOG_SCHEMA=raw-v4.4 "$BUILD/instax3_sample" \
    --card "$X3/card_capture" "$SECS" >"$X3/camera.log" 2>&1 9>&- &
CAMERA_PID=$!
deadline=$((SECONDS + SECS + 90))
while kill -0 "$CAMERA_PID" 2>/dev/null; do
    kill -0 "$LIDAR_PID" && kill -0 "$BAG_PID" || die 'Airy96 或 rosbag 在采集期间退出'
    (( SECONDS < deadline )) || die '等待 X3 录制结束超时'
    sleep .2
done
camera_rc=0
wait "$CAMERA_PID" || camera_rc=$?
CAMERA_PID=
stop_child "$LIDAR_PID" INT
LIDAR_PID=
stop_child "$BAG_PID" INT
BAG_PID=

[[ -s $AIRY/rosbag/metadata.yaml && $STOP_RC == 0 ]] || echo 'Airy96 bag 未正常封存' >&2
if [[ $camera_rc == 0 && -s $AIRY/rosbag/metadata.yaml && $STOP_RC == 0 ]]; then
    CAPTURE_STATUS=complete
fi
PHASE=export
[[ -s $X3/card_capture/camera_files.txt ]] || die '缺少 X3 StopRecording 文件列表'
echo '采集结束，正在从 X3 SD 卡导出双路视频'
"$PYTHON" "$TOOLS/export_pair.py" "$BUILD/x3_transfer" "$X3" "$DOWNLOAD_TIMEOUT" 9>&- &
EXPORT_PID=$!
if wait "$EXPORT_PID"; then
    EXPORT_RC=0
else
    EXPORT_RC=$?
fi
EXPORT_PID=
PHASE=finished
[[ $EXPORT_RC == 0 ]] || die "视频导出返回码 $EXPORT_RC，已保留下载和采集证据"
[[ $CAPTURE_STATUS == complete ]] || die "采集状态不完整（X3 返回码 $camera_rc）"
