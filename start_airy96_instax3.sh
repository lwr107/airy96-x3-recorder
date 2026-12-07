#!/usr/bin/env bash
set -e

if (( $# == 1 )) && [[ $1 == --help ]]; then
    printf 'Usage: bash %s NEW_OUTPUT_DIR SECONDS [SERIAL]\n' "${0##*/}"
    exit 0
fi
if (( $# < 2 || $# > 3 )) || [[ ! $2 =~ ^0*[1-9][0-9]*$ ]]; then
    printf 'Usage: bash %s NEW_OUTPUT_DIR SECONDS [SERIAL]\n' "${0##*/}" >&2
    exit 2
fi
if [[ -e $1 || -L $1 || ! -d $(dirname -- "$1") ]]; then
    printf 'Specify a new output directory under an existing parent directory.\n' >&2
    exit 2
fi

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
camera="$root/build/instax3/instax3_sample"
if [[ ! -x $camera ]]; then
    printf 'Build instax3_sample first. See instax3/README.md.\n' >&2
    exit 1
fi
if ! command -v ros2 >/dev/null || ! prefix=$(ros2 pkg prefix airy96_ros); then
    printf 'Build airy96_ros and source ROS 2 and the Airy96 overlay. See airy96/README.md.\n' >&2
    exit 1
fi
lidar="$prefix/lib/airy96_ros/airy96_node"
params="$root/airy96/airy96_ros/config/airy96.yaml"
if [[ ! -x $lidar || ! -r $params ]]; then
    printf 'Airy96 executable or parameter file is unavailable.\n' >&2
    exit 1
fi

lidar_pid=
camera_pid=
cleanup() {
    trap '' INT TERM
    for pid in "$lidar_pid" "$camera_pid"; do
        if [[ -n $pid ]]; then
            kill -TERM "$pid" 2>/dev/null || true
        fi
    done
    wait
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

"$lidar" --ros-args --params-file "$params" &
lidar_pid=$!
"$camera" "$@" &
camera_pid=$!

while kill -0 "$lidar_pid" 2>/dev/null && kill -0 "$camera_pid" 2>/dev/null; do
    sleep 0.1
done

status=0
if ! kill -0 "$camera_pid" 2>/dev/null; then
    wait "$camera_pid" || status=$?
    camera_pid=
else
    wait "$lidar_pid" || status=$?
    lidar_pid=
    printf 'Airy96 exited before the camera finished.\n' >&2
    if (( status == 0 )); then
        status=1
    fi
fi
exit "$status"
