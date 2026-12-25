#!/usr/bin/env bash
set -eo pipefail
root=$(cd -P "$(dirname "$0")" && pwd)
case "${1:-}" in relay|hold|follow) ;; *) exit 2 ;; esac
test "$PWD" = "$(readlink -f "$HOME/yolo_tracking/flight-current")"
test "$1" = relay || test "$(cat mode)" = "$1"
source /opt/ros/humble/setup.bash
source "$root/px4-check/install/local_setup.bash"
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$root/fastdds.xml"
exec /usr/bin/python3 -u "$root/flight_runtime.py" "$1"
