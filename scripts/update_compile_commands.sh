#!/usr/bin/env bash
set -eo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd -- "$repo_root"

source /opt/ros/jazzy/setup.bash

# Limit concurrent compiler jobs on the Ubuntu VM. Callers can override this.
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-1}"
export MAKEFLAGS="${MAKEFLAGS:--j$CMAKE_BUILD_PARALLEL_LEVEL}"

# colcon-cmake merges the package databases into build/editor/compile_commands.json.
colcon --log-base build/editor/log build --base-paths src \
    --build-base build/editor --install-base build/editor/install \
    --executor sequential --event-handlers compile_commands+ \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
                 -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
                 -DCMR_EXECUTION_BUILD_ROS=ON -DCMR_MISSION_BUILD_ROS=ON \
                 -DCMR_TRACKING_WITH_ROS=ON
