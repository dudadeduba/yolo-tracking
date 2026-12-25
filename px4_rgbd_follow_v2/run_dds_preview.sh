#!/usr/bin/env bash
# Laptop preview only. Run Agent and subscribers on an isolated loopback network.
set -e
cd "$(dirname "$0")/.."
if [[ ${1:-} != --isolated ]]; then
    exec unshare -Urn bash px4_rgbd_follow_v2/run_dds_preview.sh --isolated "$@"
fi
shift
ip link set lo up
source /opt/ros/humble/setup.bash
source "$HOME/px4_ros_uxrce_dds_ws/install/local_setup.bash"
export ROS_DOMAIN_ID=32 ROS_LOCALHOST_ONLY=0
port=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
if [[ ! -r $port || ! -w $port ]] || fuser "$port" >/dev/null 2>&1; then
    echo "CH340E unavailable or busy: $port" >&2
    exit 1
fi
mkdir -p runs/bench
base=runs/bench/joint_$(date +%Y%m%d_%H%M%S)
echo "Preview log: $base.csv"
"$HOME/px4_ros_uxrce_dds_ws/agent/bin/MicroXRCEAgent" serial -D "$port" -b 921600 >"$base.log" 2>&1 &
agent=$!
trap 'kill "$agent" 2>/dev/null || true; wait "$agent" || true' EXIT
"$HOME/yolo-env/bin/python" -u px4_rgbd_follow_v2/check_dds.py --csv "$base.csv" "$@"
