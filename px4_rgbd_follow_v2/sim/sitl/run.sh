#!/bin/bash
set -e
cd "$(dirname "$0")"
if [[ ${1:-} == dynamic || ${1:-} == late || ${1:-} == dds || ${1:-} == dds_loss || ${1:-} == dds_pilot || ${1:-} == dds_laptop ]]; then
    if [[ ! -x ../.ego/move_scene || move_scene.cpp -nt ../.ego/move_scene ]]; then bash build_scene.sh; fi
    if [[ ! -x ../.ego/install/ego_planner/lib/ego_planner/ego_planner_node || ../ego_guard.patch -nt ../.ego/install/ego_planner/lib/ego_planner/ego_planner_node ]]; then bash ../build_ego.sh; fi
fi
exec unshare -Urnim --pid --fork --kill-child bash -ec '
    ip link set lo up
    mount -t tmpfs tmpfs /tmp
    mount -t tmpfs tmpfs /dev/shm
    source /opt/ros/humble/setup.bash
    source ../.ego/install/local_setup.bash
    if [[ $1 == dds || ${1:-} == dds_loss || ${1:-} == dds_pilot || ${1:-} == dds_laptop ]]; then source "$HOME/px4_ros_uxrce_dds_ws/install/local_setup.bash"; fi
    source environment.sh
    export ROS_DOMAIN_ID=92 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
    export PX4_SIM_MODEL=gz_x500 PX4_GZ_WORLD=default HEADLESS=1 GZ_IP=127.0.0.1 GZ_PARTITION="uav_test_$$"
    export PX4_GZ_MODELS="$px4_dir/Tools/simulation/gz/models"
    export GZ_SIM_SERVER_CONFIG_PATH="$PWD/server.config"
    export PX4_PARAM_RC_CHAN_CNT=8 PX4_PARAM_RC_MAP_PITCH=2 PX4_PARAM_RC_MAP_ROLL=1 PX4_PARAM_RC_MAP_THROTTLE=3 PX4_PARAM_RC_MAP_YAW=4
    export PX4_PARAM_COM_RC_IN_MODE=3 PX4_PARAM_COM_RC_OVERRIDE=1 PX4_PARAM_RC_MAP_FLTMODE=5
    export PX4_PARAM_COM_FLTMODE3=2 PX4_PARAM_COM_FLTMODE4=2 PX4_PARAM_COM_FLTMODE6=7
    export PX4_PARAM_COM_OF_LOSS_T=1 PX4_PARAM_COM_OBL_RC_ACT=0
    export PX4_BUILD="$px4_dir/build/px4_sitl_tracking"
    export PX4_WORLD="$px4_dir/Tools/simulation/gz/worlds/default.sdf"
    exec python3 -u experiment.py "$@"
' sitl "$@"
