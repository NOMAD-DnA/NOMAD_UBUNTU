#!/bin/bash
# rosbag2 humble overlay build on the SSD (2026-11-14). Underlay: /opt/ros/humble/install + ~/nomad_ws/install (yaml_cpp_vendor).
set +u
source /opt/ros/humble/install/setup.bash
source $HOME/nomad_ws/install/setup.bash
set -u
cd /mnt/ssd/ws/rosbag2_ws
export TMPDIR=/mnt/ssd/tmp MAKEFLAGS=-j2
s=$(date +%s)
$HOME/.local/bin/colcon build --merge-install --parallel-workers 2 \
  --packages-up-to ros2bag rosbag2_storage_default_plugins \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
rc=$?
echo "BUILD_RC=$rc SECONDS=$(( $(date +%s)-s ))"
