#!/usr/bin/env python3
"""Generate online FAST-LIO reference trajectories from MID360 + Xsens IMU."""
import argparse
from contextlib import ExitStack
from datetime import datetime
import ipaddress
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
from std_msgs.msg import String
import yaml

from run_fastlio_bags import Capture, LOCALIZATION_PACKAGE, localization_environment
from fastlio_visualization import WS, rviz_session, stop_process


def hardware_config(args):
    """Read-only preflight. The driver launcher handles its own device config."""
    config = json.loads((WS / 'config/MID360_config.json').read_text())
    host = str(ipaddress.IPv4Address(args.host_ip or config['MID360']['host_net_info']['point_data_ip']))
    lidar = str(ipaddress.IPv4Address(args.lidar_ip or config['lidar_configs'][0]['ip']))
    interfaces = json.loads(subprocess.check_output(['ip', '-j', '-4', 'addr'], text=True))
    addresses = {a['local'] for i in interfaces for a in i.get('addr_info', [])}
    if host not in addresses:
        raise ValueError(f'本机没有 MID360 网口地址 {host}。请连接并配置雷达网口，或用 --host-ip 指定实际地址。')
    params = yaml.safe_load((WS / 'config/xsens_mti710.yaml').read_text())['/**']['ros__parameters']
    if not Path(params['port']).exists():
        raise ValueError(f"MTi-G-710 串口不存在：{params['port']}")
    for package in ('livox_ros_driver2', 'xsens_mti_ros2_driver'):
        get_package_prefix(package)
    return host, lidar


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--existing-sensors', action='store_true', help='仅启动算法，接入已有 /livox/lidar 和 /imu/data，不启动驱动')
    parser.add_argument('--host-ip', help='MID360 网口本机 IP，默认读取 config/MID360_config.json')
    parser.add_argument('--lidar-ip', help='MID360 IP，默认读取 config/MID360_config.json')
    parser.add_argument('--no-rviz', action='store_true', help='不打开窗口，仍发布可视化话题')
    parser.add_argument('--config', type=Path, default=WS / 'config/fastlio_mid360_mti710.yaml')
    parser.add_argument('--fixed-map', type=Path, help='Enable automatic localization against a saved fixed map')
    parser.add_argument('--localization-config', type=Path, default=LOCALIZATION_PACKAGE / 'config/fixed_map_localization.yaml')
    parser.add_argument('--output', type=Path, default=WS / 'log/fastlio_online' / datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    parser.add_argument('--duration', type=float, default=0, help='产生里程计后运行指定秒数，0 表示持续到 Ctrl+C/关闭 RViz')
    parser.add_argument('--startup-timeout', type=float, default=30, help='启动后等待有效里程计的秒数')
    parser.add_argument('--data-timeout', type=float, default=5, help='运行中雷达、IMU 或里程计无更新的超时秒数')
    args = parser.parse_args()
    for name in ('duration', 'startup_timeout', 'data_timeout'):
        value = getattr(args, name)
        if not math.isfinite(value) or value < 0 or (name != 'duration' and value == 0):
            parser.error(f'--{name.replace("_", "-")} 数值无效')
    try:
        exe = Path(get_package_prefix('fast_lio')) / 'lib/fast_lio/fastlio_mapping'
        if not exe.is_file():
            raise ValueError('请先执行 bash script/build_fastlio.sh')
        config = args.config.expanduser().resolve()
        if not config.is_file():
            raise ValueError(f'配置文件不存在：{config}')
        params = yaml.safe_load(config.read_text())['/**']['ros__parameters']
        map_frame = None
        if args.fixed_map:
            args.fixed_map = args.fixed_map.expanduser().resolve()
            for filename in ('metadata.json', 'map.npz', 'map.pcd'):
                if not (args.fixed_map / filename).is_file():
                    raise ValueError(f'固定地图文件不存在：{args.fixed_map / filename}')
            map_frame = json.loads((args.fixed_map / 'metadata.json').read_text())['map_frame']
            if map_frame in ('camera_init', 'body'):
                raise ValueError('固定地图坐标系必须区别于 camera_init 和 body')
            if not args.localization_config.expanduser().is_file():
                raise ValueError(f'定位配置不存在：{args.localization_config}')
        # These are also the topics validated and saved by Capture.
        common = params.get('common', {})
        if common.get('lid_topic') != '/livox/lidar' or common.get('imu_topic') != '/imu/data':
            raise ValueError('此入口要求配置使用 /livox/lidar 和外接 /imu/data')
        addresses = None if args.existing_sensors else hardware_config(args)
    except Exception as exc:
        parser.exit(2, f'在线启动检查失败：{exc}\n')

    output = args.output.expanduser().resolve()
    output.mkdir(parents=True, exist_ok=False)
    (output / 'config.yaml').write_text(config.read_text())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    # Fixed-map RViz receives the localizer's map/path; avoid maintaining a second live map.
    capture = Capture(output, visualize=not args.fixed_map)
    stopping = False
    children = []
    status = {'mode': 'online', 'imu_topic': '/imu/data', 'existing_sensors': args.existing_sensors,
              'use_sim_time': False, 'extrinsics': 'See config.yaml for the LiDAR-to-IMU transform',
              'parameter_overrides': {'use_sim_time': False, 'publish.map_en': False, 'pcd_save.pcd_save_en': False},
              'source_commit': subprocess.check_output(['git', '-C', str(WS / 'src/FAST_LIO'), 'rev-parse', 'HEAD'], text=True).strip()}
    result = 0
    ready = False
    if args.fixed_map:
        status['parameter_overrides'].update({'publish.scan_bodyframe_pub_en': True, 'publish.scan_publish_en': True})
        status['fixed_map'] = str(args.fixed_map.expanduser().resolve())
    live_localization = dict(state=None, received_poses=0, initial_pose=None, last_pose=None, metrics=None)

    def on_localization_status(msg):
        try:
            payload = json.loads(msg.data)
            state = payload['state']
        except (ValueError, KeyError):
            capture.get_logger().error('无法解析 /localization/status')
            return
        if state != live_localization['state']:
            descriptions = {'INITIALIZING': '正在自动搜索并确认初始位姿',
                            'TRACKING': '地图定位已确认，持续匹配固定地图',
                            'LOST': '地图匹配丢失，正在自动重新定位'}
            print(f'固定地图状态：{state}；{descriptions.get(state, "")}', flush=True)
        live_localization['state'] = state
        live_localization['metrics'] = payload.get('metrics')

    def on_localization_pose(msg):
        if msg.header.frame_id != map_frame or msg.child_frame_id != 'body':
            capture.get_logger().error('地图里程计坐标系与参考地图不一致')
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        if not all(math.isfinite(value) for value in values):
            capture.get_logger().error('地图里程计包含非有限数值')
            return
        rpy = [math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x**2 + q.y**2)),
               math.asin(max(-1., min(1., 2 * (q.w * q.y - q.z * q.x)))),
               math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))]
        pose = dict(stamp_ns=msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                    position_m=values[:3], rpy_deg=[math.degrees(angle) for angle in rpy])
        if live_localization['initial_pose'] is None:
            live_localization['initial_pose'] = pose
            print(f'首个地图位姿（IMU/body）：xyz=[{p.x:.3f}, {p.y:.3f}, {p.z:.3f}] m，'
                  f'RPY=[{", ".join(f"{angle:.2f}" for angle in pose["rpy_deg"])}]°', flush=True)
        live_localization['last_pose'] = pose
        live_localization['received_poses'] += 1

    if args.fixed_map:
        capture.create_subscription(String, '/localization/status', on_localization_status,
                                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        capture.create_subscription(Odometry, '/localization/odometry', on_localization_pose, 100)

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    def spin_for(seconds):
        deadline = time.monotonic() + seconds
        while not stopping and time.monotonic() < deadline:
            rclpy.spin_once(capture, timeout_sec=0.1)

    def start(name, command, stack, env=None):
        log = stack.enter_context((output / f'{name}.log').open('w'))
        process = subprocess.Popen(command, cwd=WS, stdout=log, stderr=subprocess.STDOUT,
                                   stdin=subprocess.DEVNULL, start_new_session=True, env=env)
        children.append((name, process))
        print(f'已启动 {name}；日志 {output / (name + ".log")}', flush=True)

    print(f'VLP-LiDAR-DART：在线 FAST-LIO 参考轨迹，结果目录：{output}', flush=True)
    print('使用外接 /imu/data；请保持传感器静止至少 6 秒。Ctrl+C 或关闭 RViz 统一停止并保存。', flush=True)
    try:
        with ExitStack() as stack:
            # Discover existing nodes before starting anything that can occupy hardware.
            spin_for(1.5)
            if capture.count_publishers('/Odometry'):
                raise RuntimeError('当前 ROS 域已有 /Odometry 发布者，请先停止已有 FAST-LIO，避免结果混入')
            if args.fixed_map and capture.count_publishers('/localization/odometry'):
                raise RuntimeError('当前 ROS 域已有地图定位发布者，请先停止已有定位节点，避免结果混入')
            if not args.existing_sensors and (capture.count_publishers('/livox/lidar') or capture.count_publishers('/imu/data')):
                raise RuntimeError('传感器话题已在发布；请使用 --existing-sensors 接入，避免重复启动驱动')
            rviz = stack.enter_context(rviz_session(not args.no_rviz, output / 'rviz.log',
                config_path=LOCALIZATION_PACKAGE / 'config/fixed_map_localization.rviz' if args.fixed_map else None))
            try:
                if not args.existing_sensors and not stopping:
                    host, lidar = addresses
                    start('mid360', ['bash', str(WS / 'script/start_mid360.sh'), host, lidar, '1'], stack)
                    start('xsens', ['bash', str(WS / 'script/start_xsens.sh')], stack)
                    spin_for(6)
                if not stopping:
                    if args.fixed_map:
                        start('localization', ['python3', '-m', 'fastlio_localization.localizer',
                            '--map', str(args.fixed_map.expanduser().resolve()),
                            '--config', str(args.localization_config.expanduser().resolve()),
                            '--output', str(output / 'localization'), '--ros-args', '-p', 'use_sim_time:=false'], stack,
                            env=localization_environment())
                    body_args = ['-p', 'publish.scan_bodyframe_pub_en:=true', '-p', 'publish.scan_publish_en:=true'] if args.fixed_map else []
                    start('mapping', [str(exe), '--ros-args', '--params-file', str(config),
                        '-p', 'use_sim_time:=false', '-p', 'publish.map_en:=false',
                        *body_args,
                        '-p', 'pcd_save.pcd_save_en:=false'], stack)
                started = time.monotonic()
                previous = dict(capture.counts)
                updated = {name: started for name in ('lidar', 'imu', 'odometry')}
                ready_at = None
                frontend_ready = False
                while not stopping:
                    rclpy.spin_once(capture, timeout_sec=0.1)
                    now = time.monotonic()
                    for name, process in children:
                        if process.poll() is not None:
                            raise RuntimeError(f'{name} 提前退出 ({process.returncode})；查看 {name}.log')
                    if rviz and rviz.poll() is not None:
                        if rviz.returncode != 0:
                            raise RuntimeError('RViz 异常退出；查看 rviz.log，或使用 --no-rviz')
                        stopping = True
                        continue
                    for name in updated:
                        if capture.counts[name] != previous[name]:
                            updated[name] = now
                    previous = dict(capture.counts)
                    if not frontend_ready and capture.counts['odometry'] and capture.counts['clouds']:
                        frontend_ready = True
                        print('已收到雷达、外接 IMU、里程计和配准点云。' +
                              ('正在等待固定地图自动定位确认。' if args.fixed_map else '在线建图中。'), flush=True)
                    if not ready and frontend_ready and (not args.fixed_map or live_localization['received_poses']):
                        ready = True
                        ready_at = now
                        if args.fixed_map:
                            print(f'地图位姿已就绪：/localization/odometry；坐标系 {map_frame}。', flush=True)
                    if not ready and now - started > args.startup_timeout:
                        if args.fixed_map and frontend_ready:
                            raise RuntimeError(f'等待自动重定位超时：状态 {live_localization["state"]}；'
                                               '检查地图覆盖、初始静置与 localization.log')
                        raise RuntimeError(f'等待有效建图超时：{capture.counts}；检查 IP、CustomMsg 格式、/imu/data 和传感器时间戳')
                    if ready:
                        stale = [name for name, stamp in updated.items() if now - stamp > args.data_timeout]
                        if stale:
                            raise RuntimeError(f'数据停止更新超过 {args.data_timeout} 秒：{", ".join(stale)}')
                        if args.duration and now - ready_at >= args.duration:
                            stopping = True
            finally:
                # Stop only drivers/algorithm started here. Existing sensors remain running.
                for _, process in reversed(children):
                    stop_process(process)
                # A fixed number of spin calls can drain only IMU callbacks and
                # miss a final cloud/map pose. Wait for frontend outputs to settle.
                drain_deadline = time.monotonic() + 2
                changed_at = time.monotonic()
                previous_outputs = None
                while time.monotonic() < drain_deadline:
                    rclpy.spin_once(capture, timeout_sec=0.03)
                    outputs = (capture.counts['odometry'], capture.counts['clouds'],
                               live_localization['received_poses'])
                    if outputs != previous_outputs:
                        changed_at = time.monotonic()
                        previous_outputs = outputs
                    if (capture.counts['odometry'] == capture.counts['clouds'] and
                            time.monotonic() - changed_at >= .2):
                        break
                if capture.view is not None:
                    capture.view.finish()
    except Exception as exc:
        status['error'] = str(exc)
        print(f'在线运行失败：{exc}', file=sys.stderr, flush=True)
        result = 1
    finally:
        capture.finish(output)
        status.update(counts=capture.counts, first_odometry_stamp=capture.first_stamp,
                      last_odometry_stamp=capture.last_stamp, invalid_values=capture.invalid,
                      nonmonotonic_odometry=capture.nonmonotonic,
                      process_exit_codes={name: process.poll() for name, process in children})
        status['passed'] = bool(ready and result == 0 and capture.invalid == 0 and capture.nonmonotonic == 0
                                and capture.counts['odometry'] == capture.counts['clouds'])
        if args.fixed_map:
            status['localization_live'] = live_localization
            local_summary = output / 'localization/summary.json'
            status['localization'] = json.loads(local_summary.read_text()) if local_summary.exists() else {'passed': False}
            status['passed'] = bool(status['passed'] and status['localization']['passed'])
        if not status['passed']:
            result = 1
        (output / 'summary.json').write_text(json.dumps(status, indent=2) + '\n')
        rclpy.try_shutdown()
        print(f'已停止并保存：{output}\n状态：{"通过" if status["passed"] else "未通过，查看 summary.json"}', flush=True)
    return result

if __name__ == '__main__':
    sys.exit(main())
