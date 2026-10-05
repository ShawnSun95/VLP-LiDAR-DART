#!/usr/bin/env bash
# Build the external Xsens IMU ROS 2 driver.
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/xsens_env.sh"
cd "$XSENS_WS"
export MAKEFLAGS="-j${BUILD_JOBS:-4}"
export CMAKE_BUILD_PARALLEL_LEVEL="${BUILD_JOBS:-4}"
colcon build --packages-select xsens_mti_ros2_driver --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
