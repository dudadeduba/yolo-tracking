#!/bin/bash
set -e
for i in {1..12}; do
    if timeout 4 ros2 param set /camera/camera depth_module.emitter_enabled 0 | grep -q 'Set parameter successful'; then
        exec taskset -c 4-7 ros2 run vins vins_node "$1"
    fi
    sleep 1
done
echo 'Could not disable IR emitter' >&2
exit 1
