#!/usr/bin/env bash
# View saved reference trajectories and registered point clouds.
set -eo pipefail
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$WS/script/xsens_env.sh"
export ROS_DOMAIN_ID="${FASTLIO_ROS_DOMAIN_ID:-82}"
export ROS_LOCALHOST_ONLY=1
exec python3 "$WS/script/fastlio_visualization.py" "$@"
