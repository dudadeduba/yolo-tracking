#!/bin/bash
# This overlay has a private subset of PX4 1.17 messages. Never source it for VINS.
set -eo pipefail
workdir=$PWD
cd -P "$(dirname "$0")"
root=$PWD
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=32 ROS_LOCALHOST_ONLY=0 PYTHONNOUSERSITE=1
if [[ ! -f px4-check/install/local_setup.bash ]]; then
    work=$(mktemp -d "$root/px4-check.XXXXXXXX")
    cd "$work"
    tar -xzmf "$root/px4_msgs_1.17.tar.gz" px4_msgs/{CMakeLists.txt,package.xml,LICENSE} \
        px4_msgs/msg/{VehicleCommand,VehicleCommandAck,VehicleStatus,VehicleLocalPosition,VehicleLandDetected,FailsafeFlags,OffboardControlMode,TrajectorySetpoint,VehicleOdometry,EstimatorStatusFlags,BatteryStatus,ManualControlSetpoint}.msg
    MAKEFLAGS=-j2 colcon build --base-paths "$work/px4_msgs" --cmake-args -DBUILD_TESTING=OFF
    ln -s "$work" "$root/px4-check"
    cd "$root"
fi
source "$root/px4-check/install/local_setup.bash"
case ${1:-read} in
    prepare) exit 0 ;;
    read) exec /usr/bin/python3 -u px4_readonly.py ;;
    shadow|ev-check|ev-preflight|rc)
        cd "$workdir"
        exec /usr/bin/python3 -u "$root/ground_link.py" "$1" ;;
    *) exit 2 ;;
esac
