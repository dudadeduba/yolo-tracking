#!/usr/bin/env bash
# Run over SSH on the Edge2. Never start a second camera stream.
export PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=32
python3 - <<'PY'
import os, time, subprocess
from pathlib import Path
busy = False
for path in Path('/sys/bus/usb/devices').glob('*'):
    if not (path/'idVendor').is_file(): continue
    try:
        if (path/'idVendor').read_text().strip() != '8086' or (path/'idProduct').read_text().strip() != '0b3a':
            continue
        bus, num = (int((path/k).read_text()) for k in ('busnum','devnum'))
        usb = f'/dev/bus/usb/{bus:03}/{num:03}'
        print('D435i USB:',usb,'speed:',(path/'speed').read_text().strip(),'rw:',os.access(usb,os.R_OK|os.W_OK))
        nodes = [usb]+['/dev/'+n.name for n in path.glob('*/video4linux/video*')]
        print('Nodes:',nodes)
        if subprocess.run(['fuser','-v',*nodes]).returncode==0:
            busy = True
    except OSError as e:
        print(e)
for f in Path('/proc').glob('[0-9]*/comm'):
    try:
        name=f.read_text().strip()
        if not name.startswith(('realsense2_cam','vins_node','component_conta')):
            continue
        print('Running:',name,f.parent.name)
        busy=True
        if name.startswith('vins_node'):
            continue
        env=dict(s.split(b'=',1) for s in (f.parent/'environ').read_bytes().split(b'\0') if b'=' in s)
        os.environ['ROS_DOMAIN_ID']=env.get(b'ROS_DOMAIN_ID',b'0').decode()
        for key in ('ROS_LOCALHOST_ONLY','RMW_IMPLEMENTATION'):
            if key.encode() in env:
                os.environ[key]=env[key.encode()].decode()
    except OSError:
        pass
print('ROS domain:',os.environ['ROS_DOMAIN_ID'])
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
rclpy.init()
node=rclpy.create_node('host2_camera_probe',start_parameter_services=False,enable_rosout=False)
seen={}
end=time.monotonic()+5
while time.monotonic()<end:
    for topic,types in node.get_topic_names_and_types():
        if topic in seen or 'sensor_msgs/msg/Image' not in types or not node.count_publishers(topic):
            continue
        seen[topic]=[]
        def read(m,k=topic):
            seen[k].append((m.header.stamp.sec,m.header.stamp.nanosec,m.width,m.height,m.encoding))
        node.create_subscription(Image,topic,read,qos_profile_sensor_data)
    rclpy.spin_once(node,timeout_sec=.1)
for topic,frames in seen.items():
    print(topic,'unique frames:',len(set(frames)), 'format:',frames[-1][2:] if frames else '-')
if not seen:
    print('No ROS Image publishers found in this domain')
node.destroy_node()
rclpy.shutdown()
if busy or seen:
    print('Camera service or device user present. Skipping direct SDK access.')
else:
    import sys
    deps=sorted((Path.home()/'yolo_tracking').glob('bench.*/python-deps/pyrealsense2'))
    if deps:
        sys.path.insert(0,str(deps[-1].parent))
    import pyrealsense2 as rs
    print('Python SDK:',rs.__file__)
    ctx=rs.context()
    for i in range(3):
        devices=list(ctx.query_devices())
        print('SDK devices:',[(d.get_info(rs.camera_info.name),d.get_info(rs.camera_info.product_id)) for d in devices])
        if devices:break
        time.sleep(1)
    import shutil
    if shutil.which('rs-enumerate-devices'):
        result=subprocess.run(['rs-enumerate-devices','-s'],capture_output=True,text=True,timeout=10)
        print('Native SDK:',(result.stdout+result.stderr)[:600])
PY
