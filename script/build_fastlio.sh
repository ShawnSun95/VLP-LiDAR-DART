#!/usr/bin/env bash
# Build the FAST-LIO reference trajectory module.
set -eo pipefail
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS"
source "$WS/script/xsens_env.sh"
export CMAKE_BUILD_PARALLEL_LEVEL="${BUILD_JOBS:-2}"
export MAKEFLAGS="-j${BUILD_JOBS:-2}"
colcon build --packages-select fast_lio --symlink-install --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
