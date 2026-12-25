#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
if [[ $# == 0 ]]; then set -- hold follow loss rc reset premature stale conflict slow abort cancel moving ev_gap denied no_change exit_denied ssh_loss other_px4; fi
for case_name in "$@"; do
    unshare -Urnim --pid --fork --kill-child bash -ec '
        ip link set lo up
        mount -t tmpfs tmpfs /tmp
        mount -t tmpfs tmpfs /dev/shm
        source /opt/ros/humble/setup.bash
        source "$HOME/px4_ros_uxrce_dds_ws/install/local_setup.bash"
        export PYTHONPATH="$PWD/deploy/host2:$PWD/px4_rgbd_follow_v2:$PYTHONPATH"
        export OPENBLAS_NUM_THREADS=1 FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/deploy/joint/fastdds.xml"
        exec /usr/bin/python3 -u deploy/test_flight_ros.py "$1"
    ' flight "$case_name"
done
