#!/bin/bash
set -euo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
franka_commit=8c946641bdedaf20c35604d8bc5a809117e4ed6c
if [[ ! -e .franka_ros2 ]]; then
  git clone --branch v3.6.1 --single-branch \
    https://github.com/frankarobotics/franka_ros2.git .franka_ros2
fi
if [[ "$(git -C .franka_ros2 rev-parse HEAD)" != "$franka_commit" ]]; then
  echo "Expected .franka_ros2 to be at Franka ROS 2 v3.6.1 ($franka_commit)." >&2
  exit 1
fi
mkdir -p .franka_deps
if [[ ! -e .env ]]; then
  printf 'USER_UID=%s\nUSER_GID=%s\n' "$(id -u)" "$(id -g)" > .env
fi
