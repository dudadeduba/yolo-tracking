#!/bin/bash
set -e
cd "$(dirname "$0")"
source environment.sh
cd "$px4_dir"
export GIT_CONFIG_COUNT=1 GIT_CONFIG_KEY_0=http.https://github.com.proxy GIT_CONFIG_VALUE_0=""
git -C src/modules/mavlink/mavlink submodule update --init --depth 1 pymavlink
echo "CONFIG_MODULES_SIMULATION_GZ_PLUGINS=n" > boards/px4/sitl/tracking.px4board
cmake -S . -B build/px4_sitl_tracking -G Ninja -DCONFIG=px4_sitl_tracking -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE="$HOME/.venvs/uav-sitl/bin/python3"
cmake --build build/px4_sitl_tracking --target px4 -j 10
