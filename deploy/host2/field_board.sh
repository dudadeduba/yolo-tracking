#!/usr/bin/env bash
set -eo pipefail
cd -P "$(dirname "$0")"
sha256sum -c --quiet SHA256SUMS
exec 9>"$HOME/yolo_tracking/.ground.lock"
flock -n 9 || { echo 'BUSY ground test'; exit 1; }
case "${1:-}" in
    probe|release) exec python3 -u field_probe.py "$1" ;;
    px4) exec bash px4_readonly.sh ;;
    build)
        bash board.sh build-planner
        test -x guarded/install/ego_planner/lib/ego_planner/traj_server
        echo 'PASS build'
        exit ;;
    shadow|ev-check|ev-preflight|rc)
        mode=$1
        bash px4_readonly.sh prepare
        if [[ $mode == shadow && ! -f guarded/install/local_setup.bash ]]; then
            echo 'FAIL run build first'; exit 1
        fi ;;
    vision|vins) mode=$1 ;;
    plan|loss|soak) mode=full
        test -f guarded/install/local_setup.bash || { echo 'FAIL run build first'; exit 1; } ;;
    *) exit 2 ;;
esac
if [[ $mode != rc ]]; then python3 -u field_probe.py; fi
if [[ $mode == shadow || $mode == ev-* || $mode == rc ]]; then
    mkdir -p sessions
    work=$(mktemp -d "$PWD/sessions/ground.XXXXXXXX")
    rc=0
    if [[ $mode == rc ]]; then
        runner=$PWD/px4_readonly.sh
        (cd "$work" && timeout --signal=INT --kill-after=8 45 bash "$runner" rc 9>&-) || rc=$?
    else
        export FIELD_SESSION_FILE="$work/location"
        export METER_SECONDS=180
        unset FIELD_CASE
        timeout --signal=INT --kill-after=20 175 bash board.sh stack "$mode" 9>&- || rc=$?
        work=$(cat "$FIELD_SESSION_FILE")
        [[ $work == "$PWD"/sessions/stack.* && -d "$work" ]] || exit 1
    fi
    cd "$work"
    for f in ground.csv ground.json; do
        [[ -f $f ]] || continue
        printf '@FIELD %s ' "$f"
        gzip -c "$f" | base64 -w0
        echo
    done
    [[ $rc == 0 && -s ground.json ]] || { echo "FAIL $mode see $work"; exit 1; }
    echo "Finished $mode"
    exit
fi
export FIELD_CASE=$1
METER_SECONDS=$(python3 -c 'import sys; from field_record import DURATIONS; print(DURATIONS[sys.argv[1]])' "$1")
export METER_SECONDS
FIELD_SESSION_FILE=$(mktemp)
export FIELD_SESSION_FILE
trap 'rm -f "$FIELD_SESSION_FILE"' EXIT
# Do not pass the lock to long-lived ROS CLI daemons.
rc=0
timeout --signal=INT --kill-after=20 "$((METER_SECONDS+180))" bash board.sh stack "$mode" 9>&- || rc=$?
work=$(cat "$FIELD_SESSION_FILE")
[[ $work == "$PWD"/sessions/stack.* && -d "$work" ]] || exit 1
cd "$work"
for f in joint.csv streams.json events.jsonl frame*.png frame*.json complete; do
    [[ -f $f ]] || continue
    printf '@FIELD %s ' "$f"
    gzip -c "$f" | base64 -w0
    echo
done
[[ $rc == 0 && -f complete && $(cat complete) == "$FIELD_CASE" ]] || { echo "FAIL $FIELD_CASE see $work"; exit 1; }
echo "Finished $FIELD_CASE"
