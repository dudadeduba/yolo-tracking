#!/usr/bin/env bash
# Board only. No arm, takeoff, automatic restart or boot-time activation.
set -eo pipefail
cd -P "$(dirname "$0")"
root=$PWD
base="$HOME/yolo_tracking"
active="$base/flight-current"
umask 077
units=(meter-navigation meter-relay meter-control meter-tracking)
action=${1:-status}
exec 8>"$base/.flight-admin.lock"
flock -n 8 || { echo 'Another flight operation is in progress'; exit 1; }

start_unit() {
    local name=$1
    shift
    systemd-run --user --collect --unit="meter-$name" --property=Restart=no \
        --property=KillMode=control-group --property=TimeoutStopSec=12s \
        --property=KillSignal=SIGINT --working-directory="$session" \
        --setenv="FIELD_SESSION_FILE=$session/$name.path" \
        /usr/bin/flock -s -n "$base/.ground.lock" /bin/bash "$root/$1" "${@:2}"
}

case "$action" in
    start)
        mode=${2:-}
        [[ $mode == hold || $mode == follow ]] || { echo 'Choose hold or follow'; exit 2; }
        [[ $(loginctl show-user "$(id -u)" -p Linger --value) == yes ]] ||
            { echo 'Need persistent user manager (Linger=yes) before starting'; exit 1; }
        if systemctl --user is-active --quiet "${units[@]}"; then echo 'Session already active'; exit 1; fi
        exec 9>"$base/.ground.lock"
        flock -n 9 || { echo 'Field test or flight already running'; exit 1; }
        sha256sum --check --quiet SHA256SUMS
        if [[ $mode == follow ]]; then test -x guarded/install/ego_planner/lib/ego_planner/traj_server; fi
        python3 field_probe.py
        bash px4_readonly.sh read
        mkdir -p sessions
        session=$(mktemp -d "$root/sessions/flight.XXXXXXXX")
        echo "$mode" > "$session/mode"
        ln -s "$session" "$session/pointer"
        mv -Tf "$session/pointer" "$active"
        # Each transient unit retains a shared lock. Ground tests require exclusive access.
        flock -s 9
        start_unit navigation board.sh stack navigation
        start_unit relay flight_process.sh relay
        start_unit control flight_process.sh "$mode"
        if [[ $mode == follow ]]; then start_unit tracking board.sh stack tracking; fi
        echo "Session $session. Check status. No control requested."
        ;;
    status|auto|manual|cancel)
        if [[ $action == status ]]; then
            for unit in "${units[@]}"; do
                echo "$unit $(systemctl --user is-active "$unit" || true)"
            done
        else
            systemctl --user is-active --quiet meter-control
        fi
        cd -P "$active"
        flock -u 8
        python3 -u "$root/flight_request.py" "$action"
        ;;
    stop)
        # Never stop localization from an old status file or without live ground telemetry.
        cd -P "$active"
        release=$(cd ../.. && pwd -P)
        bash "$release/px4_readonly.sh" read
        for unit in meter-control meter-tracking meter-relay meter-navigation; do
            if systemctl --user is-active --quiet "$unit"; then systemctl --user stop "$unit"; fi
        done
        ;;
    *) echo 'Usage: flight.sh start hold|start follow|status|auto|manual|cancel|stop'; exit 2 ;;
esac
