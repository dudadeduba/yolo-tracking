#!/bin/bash
set -e
cd "$(dirname "$0")"
source environment.sh
g++ -std=c++17 move_scene.cpp -o ../.ego/move_scene -I"$gz_prefix"/include/gz/transport13 -I"$gz_prefix/include/gz/msgs10" -I"$gz_prefix/include/gz/utils2" -I"$gz_prefix/include/gz/math7" -L"$gz_lib" -Wl,-rpath-link,"$gz_lib" -lgz-transport13 -lgz-msgs10 -lprotobuf
