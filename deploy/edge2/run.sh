#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
test "$(uname -m)" = aarch64 || { echo 'Run this on Edge2'; exit 1; }
sha256sum --check SHA256SUMS
export PYTHONNOUSERSITE=1
export LD_LIBRARY_PATH="$PWD${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$PWD/python-deps"
if [[ ! -e python-deps/.ready ]]; then
    python3 - <<'PY'
import sys, zipfile, glob
assert sys.version_info[:2]==(3,10),sys.version
for path in glob.glob('wheels/*.whl'):
    with zipfile.ZipFile(path) as w:
        w.extractall('python-deps')
PY
    touch python-deps/.ready
fi
if [[ ${1:-} == --joint ]]; then
    set +u
    source /opt/ros/humble/setup.bash
    set -u
    export ROS_DOMAIN_ID=32 ROS_LOCALHOST_ONLY=0
    exec python3 -u start_joint.py
elif [[ ${1:-} == --camera ]]; then
    python3 -m zipfile -e pyrealsense2-*.whl python-deps
    python3 -u live.py
else
    python3 bench.py
fi
