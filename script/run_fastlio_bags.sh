#!/usr/bin/env bash
# Generate reference trajectories from recorded ROS 2 bags.
set -eo pipefail
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$WS/script/xsens_env.sh"
# Isolate offline replay from live sensor nodes; RViz must use the same domain.
export ROS_DOMAIN_ID="${FASTLIO_ROS_DOMAIN_ID:-81}"
export ROS_LOCALHOST_ONLY=1
exec python3 "$WS/script/run_fastlio_bags.py" "$@"
