#!/usr/bin/env bash
# Laptop convenience wrapper. No arbitrary text is interpolated in the remote shell.
set -euo pipefail
case "$*" in
    'start hold'|'start follow'|status|auto|manual|cancel|stop) command="$*" ;;
    *) echo 'Usage: bash deploy/flight.sh {start hold|start follow|status|auto|manual|cancel|stop}' >&2; exit 2 ;;
esac
iface=$(LC_ALL=C nmcli -t -f ACTIVE,SSID,DEVICE device wifi list --rescan no |
    awk -F: '$1=="yes" && $2=="Host_2" {print $3; exit}')
if [[ -z $iface || " $(ip -4 route get 10.42.0.1) " != *" dev $iface "* ]]; then
    echo '未连接 Host_2。不要把 SSH 命令当成紧急接管手段。' >&2
    exit 1
fi
link=(ssh -T -o HostKeyAlias=edge2-host_2 -o StrictHostKeyChecking=yes \
    -o ConnectTimeout=5 -o ServerAliveInterval=2 -o ServerAliveCountMax=2 \
    khadas@10.42.0.1 "bash ~/yolo_tracking/meter-current/flight.sh $command")
if [[ $command == auto ]]; then
    exec /usr/bin/python3 "$(dirname "$0")/flight_console.py" "${link[@]}"
fi
exec "${link[@]}"
