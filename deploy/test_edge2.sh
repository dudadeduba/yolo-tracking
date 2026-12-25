#!/usr/bin/env bash
# Run in a new directory. Optionally reuse a previous upload from this laptop.
set -euo pipefail
cd "$(dirname "$0")/edge2"
reuse=''
camera=''
joint=''
samples=0
if [[ ${1:-} == --joint ]]; then
    joint=1
    shift
    if [[ ${1:-} == --samples ]]; then
        samples=1
        shift
    elif [[ ${1:-} == --collect ]]; then
        samples=collect
        shift
    fi
fi
if [[ ${1:-} == --camera ]]; then
    camera=1
    shift
fi
ssid=Host_2
iface=$(LC_ALL=C nmcli -t -f ACTIVE,SSID,DEVICE device wifi list --rescan no |
    awk -F: -v ssid="$ssid" '$1=="yes" && $2==ssid {print $3; exit}')
if [[ -z $iface ]]; then
    echo "请先连接新机的 $ssid 热点，再运行本命令。" >&2
    exit 1
fi
route=$(ip -4 route get 10.42.0.1)
if [[ " $route " != *" dev $iface "* ]]; then
    echo "10.42.0.1 未走 $ssid 所在的 $iface，请检查 VPN 或路由。当前路由为 $route" >&2
    exit 1
fi
# Different lab machines share this IP. Keep the previous machine's key intact.
ssh_options=(-o ConnectTimeout=7 -o "HostKeyAlias=edge2-${ssid,,}" -o StrictHostKeyChecking=ask)
mkdir -p ../logs
log="../logs/${ssid}_$(date +%Y%m%d_%H%M%S).log"
echo "新机测试 $ssid，日志 deploy/logs/${log##*/}"
if [[ ${1:-} == --probe ]]; then
    ssh "${ssh_options[@]}" khadas@10.42.0.1 'bash -s' < ../check_camera.sh 2>&1 | tee "$log"
    exit
fi
if [[ $# == 0 || ( $# == 1 && ${1:-} == --new-board ) ]]; then
    echo "完整上传并重新检查环境"
elif [[ $# == 2 && $1 == --reuse && $2 =~ ^bench\.[A-Za-z0-9]{8}$ ]]; then
    reuse=$2
elif [[ $# != 0 ]]; then
    echo "Usage: $0 --probe | [--camera | --joint [--samples | --collect]] [--new-board | --reuse bench.XXXXXXXX]" >&2
    exit 2
fi
sha256sum --check --quiet SHA256SUMS
files=(SHA256SUMS run.sh bench.py)
if [[ -z $reuse ]]; then
    files+=(meter.rknn sample.jpg librknnrt.so wheels px4_msgs_1.17.tar.gz)
fi
files+=(-C .. check_board.sh check_runtime.sh)
if [[ -n $joint ]]; then
    (cd ../joint && sha256sum --check --quiet JOINT_SUMS)
    files+=(-C joint JOINT_SUMS fastdds.xml d435i_joint.yaml ros_meter.py start_joint.py stop_course.py
            -C ../camera live.py -C ../../px4_rgbd_follow_v2 depth_estimator.py)
elif [[ -n $camera ]]; then
    (cd ../camera && sha256sum -c --quiet CAMERA_SUMS)
    wheel=(../camera/pyrealsense2-*.whl)
    files+=(-C camera CAMERA_SUMS live.py "${wheel[0]##*/}" -C ../../px4_rgbd_follow_v2 depth_estimator.py)
fi
upload_and_test() {
    tar -cf - "${files[@]}" |
    ssh "${ssh_options[@]}" khadas@10.42.0.1 "reuse='$reuse'; export JOINT_SAMPLES=$samples;" 'set -eu
        base="$HOME/yolo_tracking"
        mkdir -p "$base"
        exec 9>"$base/.ground.lock"
        flock -n 9 || { echo "BUSY flight or ground test"; exit 1; }
        if [ -n "$reuse" ] && [ ! -d "$base/$reuse" ]; then
            echo "Previous upload missing. Run again without --reuse." >&2
            exit 1
        fi
        dir=$(mktemp -d "$base/bench.XXXXXXXX")
        echo "Testing in $dir"
        cd "$dir"
        if [ -n "$reuse" ]; then
            for item in meter.rknn sample.jpg librknnrt.so wheels px4_msgs_1.17.tar.gz; do
                cp -a "$base/$reuse/$item" .
            done
        fi
        tar -xmf -
        if [ -f check_board.sh ]; then
            date -u
            bash check_board.sh || echo "Board inventory incomplete"
            bash check_runtime.sh || echo "Runtime inventory incomplete"
            if ! grep -aq "rockchip,rk3588" /proc/device-tree/compatible; then
                echo "RK3588 not confirmed. Skipping RK3588 benchmark." >&2
                exit 1
            fi
            echo "=== RK3588 NPU benchmark ==="
        fi
        if [ -f start_joint.py ]; then
            sha256sum -c JOINT_SUMS
            bash run.sh --joint
        elif [ -f live.py ]; then
            sha256sum -c CAMERA_SUMS
            bash run.sh --camera
        else
            bash run.sh
        fi'
}
if [[ $samples == collect ]]; then
    name=$(basename "$log" .log)
    upload_and_test 2>&1 | python3 -u ../joint/compare_samples.py "../../datasets/multimeter/to_label/$name" --collect | tee "$log"
elif [[ $samples == 1 ]]; then
    upload_and_test 2>&1 | "$HOME/yolo-env/bin/python" -u ../joint/compare_samples.py "${log%.log}_samples" | tee "$log"
else
    upload_and_test 2>&1 | tee "$log"
fi
