#!/usr/bin/env bash
# Generate online LiDAR/IMU reference trajectories.
set -eo pipefail
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$WS/script/xsens_env.sh"
# Keep the current ROS domain so --existing-sensors can join start_all.sh.
exec python3 "$WS/script/start_fastlio.py" "$@"
