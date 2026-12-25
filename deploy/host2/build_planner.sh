#!/bin/bash
# Build a private EGO overlay against the installed course dependencies.
set -eo pipefail
cd "$(dirname "$0")"
sha256sum --check --quiet SHA256SUMS
base="$PWD"
course="$HOME/d435i_vins_px4_uav/px4_ego_ws"
source /opt/ros/humble/setup.bash
source "$course/install/setup.bash"
work=$(mktemp -d "$base/planner.XXXXXXXX")
cp -R "$course/src/ego-planner-swarm/src/planner/plan_manage" "$work/plan_manage"
cd "$work"
sed -i 's/\r$//' plan_manage/src/traj_server.cpp plan_manage/include/ego_planner/ego_replan_fsm.h
for patchfile in ego_sim.patch ego_guard.patch; do
    patch --forward --batch --fuzz=0 -d plan_manage -p0 < "$base/$patchfile"
done
export MAKEFLAGS=-j2
colcon build --base-paths "$PWD/plan_manage" --cmake-args -DBUILD_TESTING=OFF
test -x install/ego_planner/lib/ego_planner/ego_planner_node
ln -s "$work" "$work/link"
mv -Tf "$work/link" "$base/guarded"
