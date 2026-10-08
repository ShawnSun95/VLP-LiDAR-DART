#!/usr/bin/env bash
# Collect VLP/LiDAR/IMU data with optional FAST-LIO and fixed-map localization.
set -eo pipefail
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$WS/script/xsens_env.sh"
exec python3 - "$WS" "$@" <<'PY'
import argparse
from datetime import datetime
import ipaddress
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

ws = Path(sys.argv[1])
parser = argparse.ArgumentParser(
    prog='bash script/start_all.sh',
    description='VLP-LiDAR-DART：同时采集 MID360、Xsens IMU 和 VLP 数据，始终保存 VLP 原始数据；可选 FAST-LIO 与固定地图自动定位。')
parser.add_argument('--host-ip', help='连接雷达的本机 IPv4，默认读取 config/MID360_config.json')
parser.add_argument('--lidar-ip', help='雷达 IPv4，默认读取 config/MID360_config.json')
parser.add_argument('--xfer-format', choices=['0', '1'], default='1', help='1=CustomMsg（默认），0=PointCloud2')
parser.add_argument('--vlp-port', default='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0',
                    help='VLP 串口，默认使用 CH340 的稳定 by-id 路径；也可填 auto 自动查找')
parser.add_argument('--no-hamming', action='store_true', help='VLP FFT 不加窗（默认使用 Hamming 窗）')
parser.add_argument('--record-dir', type=Path, default=ws / 'log' / 'sessions', help='采集目录的父目录，每次创建独立子目录')
parser.add_argument('--record-bag', action='store_true', help='同时录制雷达、两路 IMU 和 VLP 结果话题，停止后自动导出 Xsens IMU、VLP 和融合配置')
parser.add_argument('--config-template', type=Path, default=ws / 'config/ob_gins_vlp_template.yaml',
                    help='自动导出融合配置时使用的模板（默认：config/ob_gins_vlp_template.yaml）')
parser.add_argument('--fastlio', action='store_true', help='生成在线 FAST-LIO 参考轨迹并打开 RViz（MID360 CustomMsg + 外接 Xsens IMU；要求 --xfer-format 1）')
parser.add_argument('--localize', action='store_true', help='同时启动 FAST-LIO 和实时自动重定位，默认地图为 log/fixed_maps/130152_start')
parser.add_argument('--fixed-map', type=Path, help='使用指定固定地图进行实时定位，同时启用 FAST-LIO')
parser.add_argument('--localization-config', type=Path, default=ws / 'src/fastlio_localization/config/fixed_map_localization.yaml',
                    help='固定地图定位参数（配合 --localize 或 --fixed-map）')
parser.add_argument('--no-rviz', action='store_true', help='FAST-LIO/地图定位不打开图形窗口')
args = parser.parse_args(sys.argv[2:])
if args.localize and args.fixed_map is None:
    args.fixed_map = ws / 'log/fixed_maps/130152_start'
args.fastlio = args.fastlio or args.fixed_map is not None
if args.fastlio and args.xfer_format != '1':
    parser.error('FAST-LIO 和固定地图定位要求 --xfer-format 1（Livox CustomMsg）')

try:
    if args.fixed_map:
        args.fixed_map = args.fixed_map.expanduser().resolve()
        for name in ('metadata.json', 'map.npz', 'map.pcd'):
            if not (args.fixed_map / name).is_file():
                raise ValueError(f'固定地图文件不存在：{args.fixed_map / name}；请按 src/fastlio_localization/README.md 重建地图')
        args.localization_config = args.localization_config.expanduser().resolve()
        if not args.localization_config.is_file():
            raise ValueError(f'定位配置不存在：{args.localization_config}')
    config = {}
    if not args.host_ip or not args.lidar_ip:
        config = json.loads((ws / 'config/MID360_config.json').read_text())
    host = str(ipaddress.IPv4Address(args.host_ip or config['MID360']['host_net_info']['point_data_ip']))
    lidar = str(ipaddress.IPv4Address(args.lidar_ip or config['lidar_configs'][0]['ip']))
    interfaces = json.loads(subprocess.check_output(['ip', '-j', '-4', 'addr'], text=True))
    addresses = {a['local'] for i in interfaces for a in i.get('addr_info', [])}
    if host not in addresses:
        raise ValueError(f'本机网卡没有地址 {host}，请配置网卡或使用 --host-ip 指定实际地址')
    if not (ws / 'install/setup.bash').is_file():
        raise ValueError('工作空间尚未编译，请参照 README.md')
    packages = ['livox_ros_driver2', 'xsens_mti_ros2_driver', 'vlp_serial']
    if args.fastlio:
        packages.append('fast_lio')
    for package in packages:
        subprocess.run(['ros2', 'pkg', 'prefix', package], check=True, stdout=subprocess.DEVNULL)
    if args.fastlio and not (ws / 'install/fast_lio/lib/fast_lio/fastlio_mapping').is_file():
        raise ValueError('FAST-LIO 尚未编译，请执行 bash script/build_fastlio.sh')
    if args.record_bag:
        args.config_template = args.config_template.expanduser().resolve()
        if not args.config_template.is_file():
            raise ValueError(f'融合配置模板不存在：{args.config_template}')
        subprocess.run(['ros2', 'bag', 'record', '--help'], check=True, stdout=subprocess.DEVNULL)
except (OSError, ValueError, KeyError, IndexError, subprocess.CalledProcessError) as exc:
    parser.exit(2, f'启动检查失败：{exc}\n')

root = args.record_dir.expanduser().resolve()
root.mkdir(parents=True, exist_ok=True)
session = Path(tempfile.mkdtemp(prefix=datetime.now().strftime('%Y%m%d_%H%M%S_'), dir=root))
commands = []
if args.record_bag:
    topics = ['/livox/lidar', '/livox/imu', '/imu/data',
              '/vlp/position', '/vlp/rss', '/vlp/mean', '/vlp/spectrum']
    if args.fixed_map:
        topics.extend(['/localization/odometry', '/localization/status', '/tf', '/tf_static'])
    commands.append(('rosbag', ['ros2', 'bag', 'record', '-s', 'sqlite3', '-o', str(session / 'rosbag'), *topics]))
commands.extend([
    ('MID360', ['bash', str(ws / 'script/start_mid360.sh'), host, lidar, args.xfer_format]),
    ('Xsens', ['bash', str(ws / 'script/start_xsens.sh')]),
    ('VLP', ['ros2', 'launch', 'vlp_serial', 'vlp_serial.launch.py',
             f'port:={args.vlp_port}', f'use_hamming:={str(not args.no_hamming).lower()}',
             'save_data:=true', f'record_dir:={session / "vlp"}']),
])
if args.fastlio:
    fastlio_command = ['bash', str(ws / 'script/start_fastlio.sh'), '--existing-sensors',
                       '--output', str(session / 'fastlio')]
    if args.fixed_map:
        fastlio_command.extend(['--fixed-map', str(args.fixed_map),
                                '--localization-config', str(args.localization_config)])
    if args.no_rviz:
        fastlio_command.append('--no-rviz')
    commands.append(('FAST-LIO + 地图定位' if args.fixed_map else 'FAST-LIO', fastlio_command))
fastlio_mode = ('固定地图自动定位' if args.fixed_map else '参考轨迹') + ('（无 RViz）' if args.no_rviz else '（含 RViz）')
print(f'VLP-LiDAR-DART 数据采集\n采集目录：{session}\n雷达：{lidar}，本机：{host}\nVLP 原始记录：已开启；rosbag：{"已开启" if args.record_bag else "未开启"}；'
      f'FAST-LIO：{fastlio_mode if args.fastlio else "未开启"}', flush=True)
if args.fixed_map:
    print(f'固定地图：{args.fixed_map}\n地图坐标轨迹：{session / "fastlio/localization/trajectory.tum"}', flush=True)
print(f'VLP FFT 窗：{"不加窗" if args.no_hamming else "Hamming"}', flush=True)
print('启动后请保持 IMU 静止至少 6 秒。按 Ctrl+C 统一停止并保存文件。', flush=True)
children = []
stopping = False


def request_stop(signum, frame):
    global stopping
    stopping = True


def group_alive(pid):
    try:
        os.killpg(pid, 0)
        return True
    except ProcessLookupError:
        return False


def stop_process_groups(processes):
    # Include launch/ros2 grandchildren, even when their direct parent has exited.
    for sig, timeout in ((signal.SIGINT, 15), (signal.SIGTERM, 3), (signal.SIGKILL, 1)):
        for _, child in processes:
            try:
                os.killpg(child.pid, sig)
            except ProcessLookupError:
                pass
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for _, child in processes:
                child.poll()
            if not any(group_alive(child.pid) for _, child in processes):
                return
            time.sleep(0.1)
        if sig != signal.SIGKILL:
            print('仍有进程未退出，将升级停止信号；强制结束可能影响文件完整性。', flush=True)
    for _, child in processes:
        child.poll()


def stop_children():
    # Keep recording while FAST-LIO/localization finishes its pending outputs.
    stop_process_groups([(name, child) for name, child in children if name != 'rosbag'])
    stop_process_groups([(name, child) for name, child in children if name == 'rosbag'])


signal.signal(signal.SIGINT, request_stop)
signal.signal(signal.SIGTERM, request_stop)
result = 0
try:
    for name, command in commands:
        if stopping:
            break
        children.append((name, subprocess.Popen(command, cwd=ws, start_new_session=True,
                                                stdin=subprocess.DEVNULL)))
        print(f'已启动 {name} 进程（是否收到数据请检查话题）。', flush=True)
    while not stopping:
        for name, child in children:
            code = child.poll()
            if code is not None:
                print(f'{name} 提前退出（返回码 {code}），停止本次采集。', file=sys.stderr, flush=True)
                result = 1
                stopping = True
                break
        if not stopping:
            time.sleep(0.2)
except OSError as exc:
    print(f'启动失败：{exc}', file=sys.stderr)
    result = 1
finally:
    stop_children()
    for name, child in children:
        if name.startswith('FAST-LIO') and child.returncode != 0:
            print(f'{name} 保存检查未通过（返回码 {child.returncode}）；查看 {session / "fastlio/summary.json"}。',
                  file=sys.stderr, flush=True)
            result = 1
    print(f'采集已停止，文件目录：{session}', flush=True)
if args.record_bag:
    bag_dir = session / 'rosbag'
    databases = sorted(bag_dir.glob('*.db3'))
    if not databases:
        print(f'自动导出失败：未找到 rosbag 数据库：{bag_dir}', file=sys.stderr, flush=True)
        result = 1
    else:
        print('开始从已保存的 rosbag 导出 Xsens IMU、VLP 和融合配置，请等待完成。', flush=True)
        for database in databases:
            # Keep split databases separate so no export overwrites another.
            output_dir = bag_dir if len(databases) == 1 else bag_dir / database.stem
            imu_exported = False
            for label, script, filename in (
                ('IMU', 'export_rosbag_imu.py', 'imu_body.txt'),
                ('VLP', 'export_rosbag_vlp.py', 'vlp_position_rss_1hz.txt'),
            ):
                output = output_dir / filename
                command = [sys.executable, str(ws / 'script' / script), str(database), str(output)]
                if label == 'VLP':
                    if imu_exported:
                        command.extend(['--imu-file', str(output_dir / 'imu_body.txt'),
                                        '--config-template', str(args.config_template)])
                    else:
                        command.append('--no-config')
                        print(f'本次 IMU 导出失败，跳过融合配置生成（{database.name}）。',
                              file=sys.stderr, flush=True)
                try:
                    subprocess.run(command, check=True)
                except (OSError, subprocess.CalledProcessError) as exc:
                    print(f'{label} 自动导出失败（{database.name}）：{exc}',
                          file=sys.stderr, flush=True)
                    result = 1
                    if label == 'VLP' and imu_exported:
                        # Keep the VLP text even if configuration validation fails.
                        try:
                            subprocess.run(command + ['--no-config'], check=True)
                        except (OSError, subprocess.CalledProcessError) as retry_exc:
                            print(f'单独导出 VLP 失败（{database.name}）：{retry_exc}',
                                  file=sys.stderr, flush=True)
                        else:
                            print(f'VLP 已单独导出：{output}；融合配置未生成。', flush=True)
                else:
                    if label == 'IMU':
                        imu_exported = True
                    print(f'{label} 已导出：{output}', flush=True)
                    if label == 'VLP' and imu_exported:
                        print(f'融合配置已导出：{output_dir / "ob_gins_vlp.yaml"}', flush=True)
        print(f'自动导出流程结束，文件目录：{bag_dir}', flush=True)
sys.exit(result)
PY
