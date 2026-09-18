#!/usr/bin/env bash
# Source this file to use the workspace and its locally installed ROS messages.
XSENS_WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ -f "$XSENS_WS/install/setup.bash" ]]; then
  source "$XSENS_WS/install/setup.bash"
fi
XSENS_DEPS="$XSENS_WS/.local/xsens-deps/opt/ros/humble"
export CMAKE_PREFIX_PATH="$XSENS_DEPS${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export AMENT_PREFIX_PATH="$XSENS_DEPS${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export LD_LIBRARY_PATH="$XSENS_DEPS/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$XSENS_DEPS/local/lib/python3.10/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
export ROS_LOG_DIR="$XSENS_WS/log/ros"
mkdir -p "$ROS_LOG_DIR"
