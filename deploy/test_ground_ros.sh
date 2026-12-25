#!/bin/bash
set -e
cd "$(dirname "$0")/.."
exec unshare -Urnim --pid --fork --kill-child bash -ec '
    ip link set lo up
    mount -t tmpfs tmpfs /tmp
    mount -t tmpfs tmpfs /dev/shm
    source /opt/ros/humble/setup.bash
    source "$HOME/px4_ros_uxrce_dds_ws/install/local_setup.bash"
    export PYTHONPATH="$PWD/deploy/host2:$PWD/px4_rgbd_follow_v2:$PYTHONPATH"
    export OPENBLAS_NUM_THREADS=1
    exec /usr/bin/python3 -u deploy/test_ground_ros.py "$1"
' ground "${1:-ev-preflight}"
