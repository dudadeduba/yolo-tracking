#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/../.."
# Synthetic data must never reach a real ROS network.
unshare -Urn bash -ec '
ip link set lo up
source /opt/ros/humble/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/deploy/joint/fastdds.xml"
export ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1
export PYTHONPATH="$PWD/deploy/edge2:$PWD/deploy/camera:$PWD/px4_rgbd_follow_v2:$PYTHONPATH"
python3 deploy/joint/test_joint.py -v'
