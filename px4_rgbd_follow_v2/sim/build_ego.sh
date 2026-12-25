#!/bin/bash
set -eu
cd "$(dirname "$0")"
src="$PWD/../../reference/d435i_vins_px4_uav/px4_ego_ws/src/ego-planner-swarm/src"
mkdir -p .ego
cd .ego
set +u
source /opt/ros/humble/setup.bash
export MAKEFLAGS=-j2 PYTHONNOUSERSITE=1
mkdir -p plan_manage
cp -r "$src/planner/plan_manage/." plan_manage/
sed -i 's/\r$//' plan_manage/src/traj_server.cpp
patch -d plan_manage -p0 < ../ego_sim.patch
sed -i 's/\r$//' plan_manage/include/ego_planner/ego_replan_fsm.h
patch -d plan_manage -p0 < ../ego_guard.patch
colcon build --base-paths "$src"/planner/{plan_env,path_searching,bspline_opt,traj_utils} "$PWD/plan_manage" "$src"/uav_simulator/Utils/quadrotor_msgs --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF
