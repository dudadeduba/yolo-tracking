#!/bin/bash
set -e
cd "$(dirname "$0")"
if [[ ! -x .ego/install/ego_planner/lib/ego_planner/ego_planner_node || ego_guard.patch -nt .ego/install/ego_planner/lib/ego_planner/ego_planner_node ]]; then
    bash build_ego.sh
fi
exec unshare -Urni --pid --fork --kill-child bash -ec '
    ip link set lo up
    source /opt/ros/humble/setup.bash
    source .ego/install/local_setup.bash
    export PYTHONNOUSERSITE=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91 OPENBLAS_NUM_THREADS=1
    export PYTHONPATH="$PWD/..:$PYTHONPATH"
    exec /usr/bin/python3 -u follow_integration.py
'
