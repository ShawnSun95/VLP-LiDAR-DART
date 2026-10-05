#!/usr/bin/env bash
# Start external Xsens IMU acquisition on /imu/data.
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/xsens_env.sh"
cd "$XSENS_WS"
# The Xsens SDK needs the canonical tty name when scanning a port.
# Resolve the serial-number-based path on every start.
XSENS_PORT="$(python3 - "$XSENS_WS/config/xsens_mti710.yaml" <<'PY'
from pathlib import Path
import sys
import yaml
with open(sys.argv[1]) as f:
    configured_port = yaml.safe_load(f)['/**']['ros__parameters']['port']
try:
    print(Path(configured_port).resolve(strict=True))
except FileNotFoundError:
    sys.exit(f'IMU 串口不存在，请检查连接：{configured_port}')
PY
)"
exec ros2 run xsens_mti_ros2_driver xsens_mti_node --ros-args \
  --params-file "$XSENS_WS/config/xsens_mti710.yaml" -p port:="$XSENS_PORT" "$@"
