#!/usr/bin/env python3
"""Replay ROS 2 bags through FAST-LIO to save reference TUM trajectories and PCD maps."""
import argparse
from contextlib import nullcontext
import json
import math
import os
from pathlib import Path
import shutil
import signal
import sqlite3
import struct
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, Imu
from rosgraph_msgs.msg import Clock
from builtin_interfaces.msg import Time
from livox_ros_driver2.msg import CustomMsg
from ament_index_python.packages import get_package_prefix
from rosbag2_interfaces.srv import Resume
from rclpy.signals import SignalHandlerOptions
from fastlio_visualization import LiveView, rviz_session, stop_process

WS = Path(__file__).resolve().parents[1]
LOCALIZATION_PACKAGE = WS / 'src/fastlio_localization'


def localization_environment():
    """Run the workspace package directly, including before its first colcon build."""
    env = dict(os.environ)
    env['PYTHONPATH'] = os.pathsep.join(filter(None, (
        str(LOCALIZATION_PACKAGE), env.get('PYTHONPATH'))))
    env['VLP_LIDAR_WORKSPACE'] = str(WS)
    env['OPENBLAS_NUM_THREADS'] = env.get('LOCALIZATION_BLAS_THREADS', '1')
    env['OMP_NUM_THREADS'] = env.get('LOCALIZATION_BLAS_THREADS', '1')
    return env


stop = stop_process


def cloud_points(msg):
    fields = {f.name: f for f in msg.fields}
    names = ['x', 'y', 'z', 'intensity']
    if not all(n in fields and fields[n].datatype == 7 for n in names):
        raise ValueError('Expected float32 x/y/z/intensity fields')
    endian = '>' if msg.is_bigendian else '<'
    dtype = np.dtype({'names': names, 'formats': [endian+'f4']*4,
                      'offsets': [fields[n].offset for n in names], 'itemsize': msg.point_step})
    rows = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                      strides=(msg.row_step, msg.point_step))
    return np.column_stack([rows[n].ravel() for n in names]).astype('<f4')


class Capture(Node):
    def __init__(self, output, visualize=True, loop_settings=None):
        super().__init__('fastlio_replay_capture')
        self.trajectory = (output / 'trajectory.tum').open('w')
        self.points = (output / 'points.bin').open('wb')
        self.counts = {'lidar': 0, 'imu': 0, 'odometry': 0, 'clouds': 0, 'points': 0}
        self.received_stamps = {'lidar': [], 'imu': []}
        self.first_stamp = None
        self.last_stamp = None
        self.view = LiveView(self) if visualize else None
        self.invalid = 0
        self.nonmonotonic = 0
        self.keyframes = None
        self.keyframe_counts = None
        if loop_settings is not None:
            sys.path.insert(0, str(LOCALIZATION_PACKAGE))
            from fastlio_localization.offline_loop_closure import KeyframeRecorder
            self.keyframes = KeyframeRecorder(output / 'keyframes', loop_settings)
            self.counts['body_clouds'] = 0
            self.create_subscription(PointCloud2, '/cloud_registered_body', self.body_cloud, QoSProfile(depth=1000))
        self.create_subscription(Odometry, '/Odometry', self.odom, QoSProfile(depth=1000))
        self.create_subscription(PointCloud2, '/cloud_registered', self.cloud, QoSProfile(depth=100))
        self.create_subscription(CustomMsg, '/livox/lidar', lambda data: self.input_message('lidar', data), QoSProfile(depth=1000), raw=True)
        self.create_subscription(Imu, '/imu/data', lambda data: self.input_message('imu', data), QoSProfile(depth=10000), raw=True)

    def count(self, key):
        self.counts[key] += 1

    def input_message(self, key, data):
        sec, nsec = struct.unpack_from('<iI' if data[:2] == b'\x00\x01' else '>iI', data, 4)
        stamps = self.received_stamps[key]
        if len(stamps) < 2:
            stamps.append(sec * 10**9 + nsec)
        else:
            stamps[-1] = sec * 10**9 + nsec
        self.count(key)

    def odom(self, msg):
        if self.keyframes is not None and (msg.header.frame_id != 'camera_init' or msg.child_frame_id != 'body'):
            raise ValueError('Loop closure requires camera_init -> body frontend odometry')
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        stamp_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        stamp = stamp_ns / 1e9
        if not all(math.isfinite(v) for v in values):
            self.invalid += 1
        if self.last_stamp is not None and stamp <= self.last_stamp:
            self.nonmonotonic += 1
        self.first_stamp = stamp if self.first_stamp is None else self.first_stamp
        self.last_stamp = stamp
        self.trajectory.write(f'{stamp_ns // 10**9}.{stamp_ns % 10**9:09d} ' + ' '.join(f'{v:.9f}' for v in values) + '\n')
        self.count('odometry')
        if self.keyframes is not None:
            from scipy.spatial.transform import Rotation
            pose = np.eye(4)
            pose[:3, :3] = Rotation.from_quat(values[3:]).as_matrix()
            pose[:3, 3] = values[:3]
            self.keyframes.odometry(stamp_ns, pose)
        if self.view is not None:
            self.view.odom(msg)

    def cloud(self, msg):
        points = cloud_points(msg)
        valid = np.isfinite(points).all(axis=1)
        self.invalid += int((~valid).sum())
        points[valid].tofile(self.points)
        self.counts['points'] += int(valid.sum())
        self.count('clouds')
        if self.view is not None:
            self.view.cloud(points[valid], msg.header)

    def body_cloud(self, msg):
        if msg.header.frame_id != 'body':
            raise ValueError('Loop closure requires body-frame deskewed clouds')
        points = cloud_points(msg)
        if not np.isfinite(points).all():
            raise ValueError('Nonfinite body cloud')
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        self.keyframes.cloud(stamp, points)
        self.count('body_clouds')

    def finish(self, output):
        if rclpy.ok() and self.view is not None:
            self.view.finish()
        self.trajectory.close()
        self.points.close()
        if self.keyframes is not None:
            self.keyframe_counts = self.keyframes.finish()
        n = self.counts['points']
        header = ('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n'
                  'TYPE F F F F\nCOUNT 1 1 1 1\n' + f'WIDTH {n}\nHEIGHT 1\n'
                  'VIEWPOINT 0 0 0 1 0 0 0\n' + f'POINTS {n}\nDATA binary\n')
        with (output / 'map.pcd').open('wb') as dest, (output / 'points.bin').open('rb') as source:
            dest.write(header.encode())
            shutil.copyfileobj(source, dest)
        (output / 'points.bin').unlink()
        self.destroy_node()


def run(bag, output, config, rate, rviz=None, fixed_map=None, localization_config=None, loop_settings=None):
    output.mkdir(parents=True, exist_ok=False)
    shutil.copy2(config, output / 'config.yaml')
    expected = {'lidar': 0, 'imu': 0}
    input_stamps = {'/livox/lidar': [], '/imu/data': []}
    end_ns = 0
    start_ns = None
    for db in sorted(bag.glob('*.db3')):
        with sqlite3.connect(f'file:{db}?mode=ro', uri=True) as conn:
            for name, count in conn.execute('SELECT t.name,count(*) FROM messages m JOIN topics t ON t.id=m.topic_id GROUP BY t.name'):
                if name == '/livox/lidar': expected['lidar'] += count
                if name == '/imu/data': expected['imu'] += count
            for name, data in conn.execute(
                "SELECT t.name,substr(m.data,1,12) FROM messages m JOIN topics t ON t.id=m.topic_id "
                "WHERE t.name IN ('/livox/lidar','/imu/data') ORDER BY m.timestamp"):
                endian = '<' if data[:2] == b'\x00\x01' else '>'
                sec, nsec = struct.unpack_from(endian + 'iI', data, 4)
                input_stamps[name].append(sec * 10**9 + nsec)
            low, high = conn.execute('SELECT min(timestamp),max(timestamp) FROM messages').fetchone()
            if low is not None:
                start_ns = min(start_ns, low) if start_ns is not None else low
                end_ns = max(end_ns, high)
    if not all(expected.values()):
        raise ValueError(f'Missing lidar or external IMU messages: {bag}')
    input_stats = {}
    for name, stamps in input_stamps.items():
        intervals = np.diff(stamps) / 1e9
        input_stats[name] = {'messages': len(stamps), 'first_stamp': stamps[0] / 1e9,
            'last_stamp': stamps[-1] / 1e9, 'duration_s': (stamps[-1] - stamps[0]) / 1e9,
            'max_gap_s': float(intervals.max()) if len(intervals) else None,
            'nonmonotonic': int((intervals <= 0).sum())}
    exe = Path(get_package_prefix('fast_lio')) / 'lib/fast_lio/fastlio_mapping'
    capture = Capture(output, visualize=not fixed_map and (loop_settings is None or rviz is not None), loop_settings=loop_settings)
    replay_clock = [None]
    def receive_clock(msg):
        replay_clock[0] = msg.clock.sec * 10**9 + msg.clock.nanosec
    capture.create_subscription(
        Clock, '/clock', receive_clock, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    mapping = player = localizer = None
    status = {'bag': str(bag), 'expected': expected, 'input_stats': input_stats, 'rate': rate,
              'source_commit': subprocess.check_output(['git', '-C', str(WS / 'src/FAST_LIO'), 'rev-parse', 'HEAD'], text=True).strip(),
              'parameter_overrides': {'pcd_save.pcd_save_en': False, 'publish.map_en': False, 'use_sim_time': True},
              'map_description': 'Accumulated /cloud_registered XYZI in camera_init frame',
              'imu_topic': '/imu/data', 'extrinsics': 'See config.yaml for the LiDAR-to-IMU transform'}
    try:
        with (output / 'mapping.log').open('w') as mapping_log, (output / 'playback.log').open('w') as playback_log, \
                ((output / 'localization.log').open('w') if fixed_map else nullcontext()) as localization_log:
            if fixed_map:
                localizer = subprocess.Popen(['python3', '-m', 'fastlio_localization.localizer',
                    '--map', str(fixed_map), '--config', str(localization_config or LOCALIZATION_PACKAGE / 'config/fixed_map_localization.yaml'),
                    '--output', str(output / 'localization'), '--save-scans',
                    '--ros-args', '-p', 'use_sim_time:=true'],
                    stdout=localization_log, stderr=subprocess.STDOUT, start_new_session=True,
                    env=localization_environment())
                status['fixed_map'] = str(fixed_map)
                status['parameter_overrides'].update({'publish.scan_bodyframe_pub_en': True, 'publish.scan_publish_en': True})
            body_args = ['-p', 'publish.scan_bodyframe_pub_en:=true', '-p', 'publish.scan_publish_en:=true'] if fixed_map or loop_settings is not None else []
            if loop_settings is not None:
                status['parameter_overrides'].update({'publish.scan_bodyframe_pub_en': True, 'publish.scan_publish_en': True})
            mapping = subprocess.Popen([str(exe), '--ros-args', '--params-file', str(config),
                '-p', 'pcd_save.pcd_save_en:=false', '-p', 'publish.map_en:=false', *body_args,
                '-p', 'use_sim_time:=true'], stdout=mapping_log, stderr=subprocess.STDOUT, start_new_session=True)
            # Wait for actual DDS endpoints before replaying a short bag.
            ready_by = time.monotonic() + 30
            while not (capture.count_publishers('/Odometry') and
                       capture.count_subscribers('/livox/lidar') >= 2 and
                       capture.count_subscribers('/imu/data') >= 2 and
                       (loop_settings is None or capture.count_subscribers('/cloud_registered_body') >= 1) and
                       (not fixed_map or (capture.count_subscribers('/cloud_registered_body') >= 1
                                          and capture.count_subscribers('/Odometry') >= 2))):
                rclpy.spin_once(capture, timeout_sec=0.1)
                if localizer and localizer.poll() is not None:
                    raise RuntimeError('Localizer exited at startup; see localization.log')
                if mapping.poll() is not None:
                    raise RuntimeError('FAST_LIO exited at startup; see mapping.log')
                if time.monotonic() > ready_by:
                    raise TimeoutError('FAST_LIO DDS discovery timeout')
            if rviz:
                ready_by = time.monotonic() + 30
                map_topic = '/localization/map' if fixed_map else '/fastlio/map'
                path_topic = '/localization/path' if fixed_map else '/fastlio/path'
                while not (capture.count_subscribers(map_topic) and capture.count_subscribers(path_topic)):
                    rclpy.spin_once(capture, timeout_sec=0.1)
                    if rviz.poll() is not None or time.monotonic() > ready_by:
                        raise RuntimeError('RViz 未就绪；检查 RViz 日志或使用无界面模式')
            player = subprocess.Popen(['ros2', 'bag', 'play', str(bag), '--clock', '100',
                '--rate', str(rate), '--start-paused', '--disable-keyboard-controls',
                '--wait-for-all-acked', '10000', '--topics', '/livox/lidar', '/imu/data'],
                stdout=playback_log, stderr=subprocess.STDOUT, start_new_session=True)
            resume = capture.create_client(Resume, '/rosbag2_player/resume')
            ready_by = time.monotonic() + 30
            while not (resume.service_is_ready() and capture.count_publishers('/imu/data')
                       and capture.count_publishers('/livox/lidar')):
                rclpy.spin_once(capture, timeout_sec=0.1)
                if player.poll() is not None or time.monotonic() > ready_by:
                    raise RuntimeError('Paused player discovery failed; see playback.log')
            # Allow endpoint matching on both publisher and subscriber sides.
            settle_until = time.monotonic() + 2
            while time.monotonic() < settle_until:
                rclpy.spin_once(capture, timeout_sec=0.1)
            future = resume.call_async(Resume.Request())
            rclpy.spin_until_future_complete(capture, future, timeout_sec=10)
            if not future.done() or future.exception():
                raise RuntimeError('Failed to resume bag playback')
            capture.destroy_client(resume)
            deadline = time.monotonic() + (end_ns - start_ns) / 1e9 / rate + 60
            while player.poll() is None:
                rclpy.spin_once(capture, timeout_sec=0.05)
                if mapping.poll() is not None:
                    raise RuntimeError('FAST_LIO exited during replay; see mapping.log')
                if localizer and localizer.poll() is not None:
                    raise RuntimeError('Localizer exited during replay; see localization.log')
                if time.monotonic() > deadline:
                    raise TimeoutError('Bag playback timeout')
            status['playback_exit_code'] = player.returncode
            if player.returncode != 0:
                raise RuntimeError('Bag playback failed; see playback.log')
            # FAST-LIO and the localizer use ROS-time timers. Continue /clock
            # briefly after the player exits so queued final sensor messages can
            # be processed. Sensor messages and their Header stamps are unchanged.
            if replay_clock[0] is None:
                raise RuntimeError('No replay /clock received; cannot drain ROS-time timers')
            clock_start = replay_clock[0]
            stamp = clock_start
            clock_pub = capture.create_publisher(Clock, '/clock', QoSProfile(depth=1))
            drain_started = time.monotonic()
            next_clock_update = drain_started
            clock_messages = 0
            try:
                while time.monotonic() - drain_started < 3:
                    now = time.monotonic()
                    if now >= next_clock_update:
                        stamp = clock_start + int((now - drain_started) * rate * 1e9)
                        clock_pub.publish(Clock(clock=Time(sec=stamp // 10**9, nanosec=stamp % 10**9)))
                        next_clock_update = now + .01
                        clock_messages += 1
                    rclpy.spin_once(capture, timeout_sec=max(0., next_clock_update - time.monotonic()))
                status['clock_tail'] = dict(start_ns=clock_start, final_ns=stamp, messages=clock_messages,
                                            purpose='Drain ROS-time timers after playback, without adding sensor data')
            finally:
                capture.destroy_publisher(clock_pub)
    finally:
        stop(player)
        stop(localizer)
        stop(mapping)
        if loop_settings is not None:
            # Drain outputs still queued after the frontend exits; do not run any loop matching here.
            quiet_at = time.monotonic()
            previous = None
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                rclpy.spin_once(capture, timeout_sec=.03)
                counts = (capture.counts['odometry'], capture.counts['clouds'], capture.counts['body_clouds'])
                if counts != previous:
                    previous, quiet_at = counts, time.monotonic()
                if len(set(counts)) == 1 and time.monotonic() - quiet_at >= .2:
                    break
        capture.finish(output)
        status.update(counts=capture.counts, first_odometry_stamp=capture.first_stamp,
                      last_odometry_stamp=capture.last_stamp, invalid_values=capture.invalid,
                      nonmonotonic_odometry=capture.nonmonotonic,
                      mapping_exit_code=mapping.returncode if mapping else None)
        status['received_input_ranges'] = {key: {'first_ns': stamps[0] if stamps else None,
            'last_ns': stamps[-1] if stamps else None} for key, stamps in capture.received_stamps.items()}
        status['reached_last_lidar'] = (capture.last_stamp is not None and
            0 <= capture.last_stamp - input_stats['/livox/lidar']['last_stamp'] <= 0.2)
        status['passed'] = (status.get('playback_exit_code') == 0 and status['mapping_exit_code'] == 0
            and all(capture.counts[k] == v for k,v in expected.items())
            and capture.counts['odometry'] > 0 and capture.counts['points'] > 0
            and capture.counts['odometry'] == capture.counts['clouds']
            and capture.invalid == 0 and capture.nonmonotonic == 0 and status['reached_last_lidar'])
        if fixed_map:
            local_summary = output / 'localization/summary.json'
            status['localization'] = json.loads(local_summary.read_text()) if local_summary.exists() else {'passed': False}
            last_local = status['localization'].get('last_pose_stamp_ns', -1) / 1e9
            status['localization_reached_last_lidar'] = 0 <= last_local - input_stats['/livox/lidar']['last_stamp'] <= .2
            status['passed'] = bool(status['passed'] and status['localization']['passed']
                                   and status['localization_reached_last_lidar'] and localizer.returncode == 0)
        if loop_settings is not None:
            status['keyframe_capture'] = capture.keyframe_counts
            status['passed'] = bool(status['passed'] and capture.keyframe_counts['unmatched_scans'] == 0
                                   and capture.keyframe_counts['synchronized_scans'] == capture.counts['odometry']
                                   and capture.counts['body_clouds'] == capture.counts['odometry'])
        (output / 'summary.json').write_text(json.dumps(status, indent=2) + '\n')
        print(json.dumps(status, indent=2), flush=True)
    if not status['passed']:
        raise RuntimeError(f'Output validation failed: {output / "summary.json"}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags', nargs='*', type=Path, help='ROS2 bag directories; defaults to all log/sessions/*/rosbag')
    parser.add_argument('--config', type=Path, default=WS / 'config/fastlio_mid360_mti710.yaml')
    parser.add_argument('--output', type=Path, default=WS / 'log/fastlio' / time.strftime('%Y%m%d_%H%M%S'))
    parser.add_argument('--rate', type=float, default=0.5)
    parser.add_argument('--ros-domain-id', type=int, help='Use a separate DDS domain for concurrent offline runs')
    parser.add_argument('--fixed-map', type=Path, help='Automatically localize against this immutable map artifact')
    parser.add_argument('--localization-config', type=Path, default=LOCALIZATION_PACKAGE / 'config/fixed_map_localization.yaml')
    parser.add_argument('--loop-closure', action='store_true', help='Save keyframes; detect loops, optimize with Ceres and rebuild a map after replay')
    parser.add_argument('--loop-config', type=Path, default=LOCALIZATION_PACKAGE / 'config/offline_loop_closure.yaml')
    parser.add_argument('--loop-reference-map', type=Path, help='Align the rebuilt map to the existing fixed-map frame')
    parser.add_argument('--loop-optimizer', type=Path, help='Explicit compiled Ceres pose graph optimizer')
    parser.add_argument('--rviz', action='store_true', help='打开点云/轨迹可视化；最后一段结束后保留窗口')
    parser.add_argument('--no-hold', action='store_true', help='回放结束后自动关闭 RViz')
    args = parser.parse_args()
    if args.loop_closure and args.fixed_map:
        parser.error('--loop-closure is the offline mapping mode; use --loop-reference-map to align coordinates')
    if not args.loop_closure and (args.loop_reference_map or args.loop_optimizer):
        parser.error('--loop-reference-map / --loop-optimizer require --loop-closure')
    loop_settings = optimizer = None
    if args.loop_closure:
        sys.path.insert(0, str(LOCALIZATION_PACKAGE))
        from fastlio_localization.offline_loop_closure import optimizer_executable, process, read_settings
        try:
            loop_settings = read_settings(args.loop_config)
            optimizer = optimizer_executable(args.loop_optimizer)
            if args.loop_reference_map:
                for filename in ('map.npz', 'map.pcd', 'metadata.json'):
                    if not (args.loop_reference_map.expanduser() / filename).is_file():
                        raise ValueError(f'Missing reference map file: {filename}')
        except (OSError, ValueError) as error:
            parser.error(str(error))
    if not math.isfinite(args.rate) or args.rate <= 0: parser.error('--rate must be positive')
    if args.ros_domain_id is not None:
        if not 0 <= args.ros_domain_id <= 232:
            parser.error('--ros-domain-id must be in [0, 232]')
        os.environ['ROS_DOMAIN_ID'] = str(args.ros_domain_id)
    bags = args.bags or sorted((WS / 'log/sessions').glob('*/rosbag'))
    if not bags: parser.error('No bag directories found')
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    try:
        for i, bag in enumerate(bags):
            rviz_log = args.output / f'{bag.resolve().parent.name}_rviz.log'
            with rviz_session(args.rviz, rviz_log, sim_time=True,
                              config_path=LOCALIZATION_PACKAGE / 'config/fixed_map_localization.rviz' if args.fixed_map else None) as rviz:
                session_output = args.output.resolve() / bag.resolve().parent.name
                run(bag.resolve(), session_output, args.config.resolve(), args.rate, rviz,
                    args.fixed_map.resolve() if args.fixed_map else None, args.localization_config.resolve(), loop_settings)
                if args.loop_closure:
                    print('回放结束，开始离线回环和 Ceres 优化。', flush=True)
                    process(session_output, settings=loop_settings, optimizer=optimizer,
                            reference_map=args.loop_reference_map.expanduser().resolve() if args.loop_reference_map else None)
                if rviz and not args.no_hold and i == len(bags) - 1:
                    print('回放与保存完成。可继续查看最终点云/轨迹；关闭 RViz 或 Ctrl+C 退出。', flush=True)
                    while rviz.poll() is None:
                        time.sleep(0.2)
                if rviz and rviz.poll() not in (None, 0):
                    raise RuntimeError(f'RViz 异常退出，查看 {rviz_log}')
    except KeyboardInterrupt:
        print('已停止回放。', flush=True)
        if args.loop_closure:
            raise SystemExit(130)
    finally:
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
