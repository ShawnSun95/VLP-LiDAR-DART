#!/usr/bin/env bash
# Build the Livox SDK2 and MID360 ROS 2 driver.
set -eo pipefail
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS"
if ! pkg-config --exists apr-1 || ! { pkg-config --exists pcl_common || pkg-config --exists pcl_common-1.12; }; then
  echo '请先执行: sudo apt-get install -y libapr1-dev libpcl-dev ros-humble-pcl-conversions' >&2
  exit 1
fi
touch third_party/COLCON_IGNORE
cmake -S third_party/Livox-SDK2 -B third_party/Livox-SDK2/build \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$WS/.local/livox-sdk2"
cmake --build third_party/Livox-SDK2/build -j "${BUILD_JOBS:-4}"
cmake --install third_party/Livox-SDK2/build
cp src/livox_ros_driver2/package_ROS2.xml src/livox_ros_driver2/package.xml
export CMAKE_PREFIX_PATH="$WS/.local/livox-sdk2${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export CMAKE_BUILD_PARALLEL_LEVEL="${BUILD_JOBS:-4}"
export MAKEFLAGS="-j${BUILD_JOBS:-4}"
colcon build --packages-select livox_ros_driver2 --executor sequential \
  --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  -DCMAKE_INSTALL_RPATH="$WS/.local/livox-sdk2/lib" \
  -DLIVOX_LIDAR_SDK_LIBRARY="$WS/.local/livox-sdk2/lib/liblivox_lidar_sdk_shared.so" \
  -DLIVOX_LIDAR_SDK_INCLUDE_DIR="$WS/.local/livox-sdk2/include"
