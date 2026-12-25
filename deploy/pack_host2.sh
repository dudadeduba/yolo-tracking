#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
cp ../px4_rgbd_follow_v2/sim/ego_{sim,guard}.patch "$work/"
cp ../docs/机载部署.md "$work/README.md"
cp -r host2/{*.sh,*.py,bytetrack} edge2/{px4_msgs_1.17.tar.gz,bench.py,run.sh,librknnrt.so,wheels} build_v2/{meter.rknn,sample.jpg} \
   joint/{ros_meter.py,start_joint.py,stop_course.py,d435i_joint.yaml,fastdds.xml} camera/live.py \
   ../px4_rgbd_follow_v2/{offboard_guard,px4_link,trajectory_gate,meter_core,target_ros,follow_node,follow_world,target_tracker,follow_core,depth_estimator,sim/tracking}.py "$work/"
(
    cd "$work"
    find . -name __pycache__ -type d -prune -exec rm -rf {} +
    find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS
    sha256sum -c --quiet SHA256SUMS
    tar -czf - .
) > build_v2/host2.tar.gz
(cd build_v2 && sha256sum host2.tar.gz > host2.tar.gz.sha256)
