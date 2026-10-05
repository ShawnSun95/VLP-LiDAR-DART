#!/usr/bin/env bash
# Start MID360 point cloud and internal IMU acquisition.
set -eo pipefail
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [ "$#" -lt 2 ] || [ "$#" -gt 3 ]; then
  echo "VLP-LiDAR-DART | 用法: bash $0 <Orin连接雷达的网口IPv4> <MID360的IPv4> [1=FAST-LIO CustomMsg（默认）, 0=RViz PointCloud2]" >&2
  exit 2
fi
XFER_FORMAT="${3:-1}"
case "$XFER_FORMAT" in
  0|1) ;;
  *) echo '点云格式只能为 0（RViz）或 1（FAST-LIO）' >&2; exit 2 ;;
esac
if [ ! -f "$WS/install/setup.bash" ]; then
  echo '驱动尚未编译，请先运行 bash script/build_livox.sh' >&2
  exit 1
fi
source "$WS/install/setup.bash"
export LD_LIBRARY_PATH="$WS/.local/livox-sdk2/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
mkdir -p "$WS/config" "$WS/log/ros"
export ROS_LOG_DIR="$WS/log/ros"
python3 - "$WS" "$1" "$2" <<'PY'
import ipaddress
import json
from pathlib import Path
import subprocess
import sys

root = Path(sys.argv[1])
host = str(ipaddress.IPv4Address(sys.argv[2]))
lidar = str(ipaddress.IPv4Address(sys.argv[3]))
interfaces = json.loads(subprocess.check_output(['ip', '-j', '-4', 'addr']))
addresses = {a['local'] for i in interfaces for a in i.get('addr_info', [])}
if host not in addresses:
    sys.exit(f'本机网卡没有地址 {host}，请先配置连接雷达的网口。')
config = json.loads((root / 'src/livox_ros_driver2/config/MID360_config.json').read_text())
for key in ('cmd_data_ip', 'push_msg_ip', 'point_data_ip', 'imu_data_ip'):
    config['MID360']['host_net_info'][key] = host
config['lidar_configs'][0]['ip'] = lidar
(root / 'config/MID360_config.json').write_text(json.dumps(config, indent=2) + '\n')
PY
exec ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
  -p xfer_format:="$XFER_FORMAT" -p multi_topic:=0 -p data_src:=0 \
  -p publish_freq:=10.0 -p output_data_type:=0 -p frame_id:=livox_frame \
  -p user_config_path:="$WS/config/MID360_config.json"
