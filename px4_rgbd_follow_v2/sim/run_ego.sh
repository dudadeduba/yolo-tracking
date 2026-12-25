#!/bin/bash
set -e
cd "$(dirname "$0")"
if [[ ! -f .ego/install/ego_planner/share/ego_planner/package.xml ]]; then
    bash build_ego.sh
fi
# Isolate DDS discovery and traffic from the aircraft, even on its Wi-Fi.
exec unshare -Urni --pid --fork --kill-child bash -ec '
    ip link set lo up
    export PYTHONNOUSERSITE=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91 OPENBLAS_NUM_THREADS=1
    source /opt/ros/humble/setup.bash
    source .ego/install/local_setup.bash
    exec /usr/bin/python3 -u ego_sim.py "$@"
' sim "$@"
