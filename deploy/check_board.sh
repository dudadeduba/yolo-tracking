#!/usr/bin/env bash
# Run from the laptop with ssh user@board 'bash -s' < deploy/check_board.sh
# Only inspect the current environment. No ROS node or device is started.
echo '=== Board ==='
for key in model compatible; do
    if [ -r "/proc/device-tree/$key" ]; then
        tr '\0' '\n' < "/proc/device-tree/$key"
    fi
done
uname -mr
grep '^PRETTY_NAME=' /etc/os-release
df -h "$HOME"
free -h
echo '=== Devices and existing services ==='
ls -l /dev/serial/by-id/ /dev/ttyUSB* /dev/rknpu* /dev/dri/render* 2>/dev/null
for port in /dev/ttyUSB*; do
    [ -e "$port" ] || continue
    if [ -r "$port" ] && [ -w "$port" ]; then echo "$port accessible"; else echo "$port permission missing"; fi
done
if command -v lsusb >/dev/null; then
    lsusb | grep -Ei '8086:0b3a|1a86:7523|PX4|RealSense'
    lsusb -t | grep uvcvideo
fi
pgrep -l -f '[M]icroXRCEAgent|[r]ealsense2_camera|[v]ins_node|[v]ins_px4_bridge' || true
shopt -s nullglob
ports=(/dev/video* /dev/ttyUSB*)
if (( ${#ports[@]} )); then fuser -v "${ports[@]}" 2>&1; fi
echo '=== ROS and runtime ==='
ls /opt/ros/ 2>/dev/null
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-unset} ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-unset}"
if [ -r /opt/ros/humble/setup.bash ]; then source /opt/ros/humble/setup.bash; fi
command -v MicroXRCEAgent
ldconfig -p | grep -E 'librknnrt|librealsense'
find "$HOME" /opt -maxdepth 7 \( -name MicroXRCEAgent -o -name librknnrt.so -o -path '*/px4_msgs/package.xml' -o -name pyvenv.cfg \) -print 2>/dev/null
python3 - <<'PY'
import sys, importlib.util
print(sys.executable, sys.version.split()[0])
for m in 'numpy cv2 pyrealsense2 rclpy px4_msgs ultralytics lap rknnlite'.split():
    print(m, 'found' if importlib.util.find_spec(m) else 'not visible')
PY
