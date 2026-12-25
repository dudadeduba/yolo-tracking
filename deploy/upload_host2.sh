#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
case "${1:-check}" in check|joint) action=${1:-check};; *) echo 'Usage: bash deploy/upload_host2.sh [check|joint]'; exit 2;; esac
iface=$(LC_ALL=C nmcli -t -f ACTIVE,SSID,DEVICE device wifi list --rescan no |
    awk -F: '$1=="yes" && $2=="Host_2" {print $3; exit}')
if [[ -z $iface || " $(ip -4 route get 10.42.0.1) " != *" dev $iface "* ]]; then
    echo '请先连接 Host_2 并检查路由。' >&2
    exit 1
fi
mkdir -p logs
log="logs/Host_2_release_$(date +%Y%m%d_%H%M%S).log"
echo "Local log deploy/$log"
ssh_args=(-o ConnectTimeout=8 -o HostKeyAlias=edge2-host_2 -o StrictHostKeyChecking=yes khadas@10.42.0.1)
if [[ $action == joint ]]; then
    ssh "${ssh_args[@]}" 'flock -n "$HOME/yolo_tracking/.ground.lock" bash "$HOME/yolo_tracking/meter-current/board.sh" joint' 2>&1 | tee "$log"
    exit
fi
(cd build_v2 && sha256sum -c host2.tar.gz.sha256)
ssh "${ssh_args[@]}" 'set -eu
    grep -aq rockchip,rk3588 /proc/device-tree/compatible
    base="$HOME/yolo_tracking"
    mkdir -p "$base"
    exec 9>"$base/.ground.lock"
    flock -n 9 || { echo "BUSY flight or ground test"; exit 1; }
    dir=$(mktemp -d "$base/meter.XXXXXXXX")
    echo "Release $dir"
    cd "$dir"
    tar -xzmf -
    sha256sum -c --quiet SHA256SUMS
    bash board.sh check
    ln -s "$dir" "$dir/active"
    mv -Tf "$dir/active" "$base/meter-current"
    echo "Installed $dir"' < build_v2/host2.tar.gz 2>&1 | tee "$log"
