#!/usr/bin/env bash
# All commands run from the laptop. Use only the pinned Host_2 key.
set -euo pipefail
cd "$(dirname "$0")"
case ${1:-} in
    install|probe|release|px4|rc|shadow|ev-check|ev-preflight|build|vision|vins|plan|loss|soak) action=$1 ;;
    *) echo 'Usage: bash deploy/field.sh install|probe|release|px4|rc|shadow|ev-check|ev-preflight|build|vision|vins|plan|loss|soak'; exit 2 ;;
esac
mkdir -p logs/field
dir=$(mktemp -d "logs/field/$(date +%Y%m%d_%H%M%S)_$action.XXXXXX")
echo "本次结果 deploy/$dir"
trap 'echo "FAIL $action，检查 deploy/$dir 下的日志"' ERR
if [[ $action == install ]]; then
    bash upload_host2.sh | tee "$dir/terminal.log"
    grep -q '^Installed ' "$dir/terminal.log"
    if grep -q '^MISSING ' "$dir/terminal.log"; then
        echo 'FAIL 有课程依赖缺失，见 MISSING 行'
        exit 1
    fi
    echo 'PASS install'
    exit
fi
iface=$(LC_ALL=C nmcli -t -f ACTIVE,SSID,DEVICE device wifi list --rescan no |
    awk -F: '$1=="yes" && $2=="Host_2" {print $3; exit}')
if [[ -z $iface || " $(ip -4 route get 10.42.0.1) " != *" dev $iface "* ]]; then
    echo 'FAIL 当前路由未连接 Host_2'
    exit 1
fi
ssh -n -o ConnectTimeout=8 -o ServerAliveInterval=10 -o ServerAliveCountMax=3 \
    -o HostKeyAlias=edge2-host_2 -o StrictHostKeyChecking=yes khadas@10.42.0.1 \
    "cd ~/yolo_tracking/meter-current && bash field_board.sh $action" 2>&1 |
    /usr/bin/python3 -u field_report.py receive "$dir"
case $action in
    rc|shadow|ev-check|ev-preflight)
        /usr/bin/python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); sys.exit(0 if d["case"]==sys.argv[2] and d["rows"]>0 else 1)' "$dir/ground.json" "$action"
        echo "PASS $action (ground only)" ;;
    vision|vins|plan|loss|soak)
        rc=0
        /usr/bin/python3 field_report.py "$action" "$dir" | tee "$dir/report.txt" || rc=1
        if [[ $action == vision ]]; then
            ~/yolo-env/bin/python field_compare.py "$dir" | tee "$dir/compare.txt" || rc=1
            echo "查看对比图 deploy/$dir/compare.jpg"
        fi
        if ((rc)); then echo "FAIL $action"; exit 1; fi
        echo "PASS $action" ;;
esac
