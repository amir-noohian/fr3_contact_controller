#!/bin/bash
set -eo pipefail

cd /ros2_ws
rm -f /tmp/franka_workspace_ready
source /opt/ros/jazzy/setup.bash
vcs import src/dependencies < src/franka_ros2/dependency.repos --recursive --skip-existing

patch=/ros2_ws/src/franka_ros2/patches/manage_overruns.patch
ros2_control=/ros2_ws/src/dependencies/ros2_control
if [[ -f "$patch" ]] && ! git -C "$ros2_control" apply --reverse --check "$patch" 2>/dev/null; then
  if ! git -C "$ros2_control" apply "$patch"; then
    echo "Warning: Franka's manage_overruns patch did not apply. Check the ros2_control checkout." >&2
  fi
fi

touch /tmp/franka_workspace_ready
exec "$@"
