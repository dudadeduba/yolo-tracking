#!/usr/bin/env bash
# Read-only follow-up on Edge2, invoked with ssh khadas@10.42.0.1 'bash -s' < deploy/check_runtime.sh
export PYTHONDONTWRITEBYTECODE=1
export ROS_DOMAIN_ID=32 ROS_LOCALHOST_ONLY=0
ws="$HOME/d435i_vins_px4_uav/IARC_dev/ros2_ws"
echo '=== ROS overlay ==='
for setup in /opt/ros/humble/setup.bash "$ws/install/local_setup.bash"; do
    if [[ -r $setup ]]; then echo "Loading $setup"; source "$setup"; else echo "Missing $setup"; fi
done
if command -v ros2 >/dev/null; then
    for pkg in px4_msgs realsense2_camera; do ros2 pkg prefix "$pkg"; done
fi
echo '=== Python imports and PX4 message versions ==='
python3 - <<'PY'
from importlib import import_module
for module in ('rclpy','px4_msgs.msg','pyrealsense2','rknnlite.api','numpy','cv2','lap','ultralytics'):
    try:
        m = import_module(module)
        print(module, m.__file__)
        if module == 'px4_msgs.msg':
            for name in ['VehicleAttitude','VehicleLocalPosition','VehicleStatus','SensorCombined']:
                cls = getattr(m,name,None)
                print(name, getattr(cls,'MESSAGE_VERSION','unknown') if cls else 'missing')
    except Exception as error:
        print(module, str(error))
PY
echo '=== NPU driver and runtime ==='
id -nG
for device in /sys/class/drm/renderD*; do
    [[ -d $device ]] || continue
    node=/dev/dri/${device##*/}
    echo "$node driver=$(readlink -f "$device/device/driver")"
    [[ -r $node && -w $node ]] && echo 'user has read/write access'
done
for version in /sys/module/rknpu/version /sys/kernel/debug/rknpu/version; do
    if [[ -r $version ]]; then cat "$version"; fi
done
find /usr /opt "$HOME" \( -name 'librknnrt.so*' -o -name 'pyrealsense2*.so*' -o -name 'rknnlite' -o -name pyvenv.cfg -o -path '*/px4_msgs/share/px4_msgs/package.xml' \) -print 2>/dev/null | head -60
echo '=== USB ==='
lsusb
lsusb -t | grep uvcvideo
if [[ -d /dev/serial/by-id ]]; then ls -l /dev/serial/by-id/; else echo "No USB serial device detected"; fi
