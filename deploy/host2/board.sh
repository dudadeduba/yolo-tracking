#!/usr/bin/env bash
set -eo pipefail
cd -P "$(dirname "$0")"
case "${1:-check}" in
check)
    bash run.sh
    export PYTHONPATH="$PWD/python-deps"
    export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
    python3 selftest.py
    python3 -c "from selftest import check_npu; check_npu()"
    source /opt/ros/humble/setup.bash
    python3 -c 'import ros_meter, start_joint, tracking, meter_tracks, follow_node, target_ros'
    course="$HOME/d435i_vins_px4_uav"
    for ws in rs_ws vins_ws_clean IARC_dev/ros2_ws px4_ego_ws; do
        setup="$course/$ws/install/setup.bash"
        if [[ -f $setup ]]; then echo "Found $setup"; else echo "MISSING $setup"; fi
    done
    if [[ -f "$course/px4_ego_ws/install/setup.bash" ]]; then
        source "$course/px4_ego_ws/install/setup.bash"
        for pkg in ego_cloud_bridge ego_planner ego_px4_control; do
            ros2 pkg prefix "$pkg" || echo "MISSING $pkg"
        done
    fi
    echo 'PASS offline NPU and tracking checks'
    ;;
build-planner)
    exec bash build_planner.sh
    ;;
stack|preview|observe)
    sha256sum --check --quiet SHA256SUMS
    export ROS_DOMAIN_ID=32 ROS_LOCALHOST_ONLY=0 OPENBLAS_NUM_THREADS=1 PYTHONNOUSERSITE=1
    export PYTHONPATH="$PWD/python-deps"
    export LD_LIBRARY_PATH="$PWD${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    source /opt/ros/humble/setup.bash
    if [[ $1 == stack ]]; then
        mode=${2:-preview}
        case "$mode" in
        full|vision|vins|shadow|ev-check|ev-preflight|navigation|tracking)
            course="$HOME/d435i_vins_px4_uav"
            export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1
            source "$course/rs_ws/install/setup.bash"
            if [[ $mode != vision ]]; then source "$course/vins_ws_clean/install/setup.bash"; fi
            if [[ $mode == full || $mode == shadow || $mode == ev-* || $mode == navigation || $mode == tracking ]]; then
                source "$course/IARC_dev/ros2_ws/install/setup.bash"
            fi
            if [[ $mode == full || $mode == shadow || $mode == tracking ]]; then
                source "$course/px4_ego_ws/install/setup.bash"
                source "$PWD/guarded/install/local_setup.bash"
            fi
            ;;
        preview) ;;
        *) echo 'stack preview|vision|vins|full|shadow|ev-check|ev-preflight'; exit 2;;
        esac
        if [[ $mode == tracking ]]; then
            unset FIELD_CASE JOINT_SAMPLES
            export METER_CONTINUOUS=1
        else
            unset METER_CONTINUOUS
        fi
        export METER_SECONDS=${METER_SECONDS:-300}
        export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds.xml"
        root="$PWD"
        mkdir -p sessions
        work=$(mktemp -d "$root/sessions/stack.XXXXXXXX")
        if [[ -n ${FIELD_SESSION_FILE:-} ]]; then
            printf '%s\n' "$work" > "$FIELD_SESSION_FILE"
        fi
        echo "Session $work domain $ROS_DOMAIN_ID"
        cd "$work"
        exec ros2 launch "$root/meter.launch.py" mode:="$mode"
    fi
    if [[ $1 == preview ]]; then
        exec python3 -u follow_node.py
    fi
    mkdir -p sessions
    root="$PWD"
    work=$(mktemp -d "$root/sessions/observe.XXXXXXXX")
    echo "Session $work"
    cd "$work"
    exec python3 -u "$root/observe.py"
    ;;
joint)
    mkdir -p sessions
    work=$(mktemp -d "$PWD/sessions/test.XXXXXXXX")
    echo "Session $work"
    cp -a wheels bytetrack *.py *.sh *.yaml *.xml px4_msgs_1.17.tar.gz *.jpg *.so *.rknn *.patch README.md SHA256SUMS "$work/"
    cd "$work"
    export METER_PRESERVE_COURSE=1 METER_BYTETRACK=1 OPENBLAS_NUM_THREADS=1
    bash run.sh --joint 2>&1 | tee session.log
    ;;
*) echo 'Usage: bash board.sh [check|joint|preview|observe|build-planner|stack]' >&2; exit 2;;
esac
