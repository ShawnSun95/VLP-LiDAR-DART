#!/usr/bin/env python3
"""Visualize live or saved FAST-LIO reference trajectories and maps."""
import argparse
from collections import OrderedDict, deque
from contextlib import contextmanager
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
import yaml
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import StaticTransformBroadcaster
from nav_msgs.msg import Path as PathMsg
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header

WS = Path(__file__).resolve().parents[1]
VIEW_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def stop_process(process):
    """Stop only the process group created by this launcher, including ROS children."""
    if process is None:
        return
    for sig, timeout in ((signal.SIGINT, 10), (signal.SIGTERM, 3), (signal.SIGKILL, 1)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            continue
        # The parent may have exited before its children. Check the whole group.
        try:
            os.killpg(process.pid, 0)
        except ProcessLookupError:
            break
    process.poll()


@contextmanager
def rviz_session(enabled, log_path, sim_time=False, static_result=False, config_path=None, fixed_frame=None):
    process = None
    try:
        if enabled:
            if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
                raise RuntimeError('没有图形显示环境；请在桌面终端运行，或选择无 RViz 模式。')
            rviz_config = Path(config_path) if config_path else WS / 'config/fastlio.rviz'
            if static_result:
                config = yaml.safe_load(rviz_config.read_text())
                if fixed_frame:
                    config['Visualization Manager']['Global Options']['Fixed Frame'] = fixed_frame
                config['Visualization Manager']['Displays'] = [d for d in config['Visualization Manager']['Displays']
                    if d['Name'] in ('Accumulated map', 'Motion trajectory')]
                rviz_config = Path(log_path).with_suffix('.rviz')
                rviz_config.write_text(yaml.safe_dump(config, sort_keys=False))
            exe = Path(get_package_prefix('rviz2')) / 'lib/rviz2/rviz2'
            with Path(log_path).open('w') as log:
                process = subprocess.Popen([str(exe), '-d', str(rviz_config),
                    '--ros-args', '-p', f'use_sim_time:={str(sim_time).lower()}'],
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            topics = ('固定地图 /localization/map，定位轨迹 /localization/path' if config_path
                      else '累计点云 /fastlio/map，运动轨迹 /fastlio/path')
            print(f'RViz：{topics}；日志 {log_path}', flush=True)
        yield process
    finally:
        stop_process(process)


def cloud_message(points, header):
    points = np.asarray(points, dtype='<f4').reshape(-1, 4)
    msg = PointCloud2(header=header, height=1, width=len(points), is_bigendian=False,
                      is_dense=True, point_step=16, row_step=16 * len(points))
    msg.fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
    msg.data = points.tobytes()
    return msg


class LiveView:
    """A display-only voxel map; saved PCD and TUM retain all received output."""
    def __init__(self, node, voxel_size=0.15, max_points=200000, max_poses=50000):
        self.node = node
        self.voxel_size = voxel_size
        self.max_points = max_points
        self.voxels = OrderedDict()
        self.poses = deque(maxlen=max_poses)
        self.header = Header(frame_id='camera_init')
        self.map_pub = node.create_publisher(PointCloud2, '/fastlio/map', VIEW_QOS)
        self.path_pub = node.create_publisher(PathMsg, '/fastlio/path', VIEW_QOS)
        self.dirty = False
        self.timer = node.create_timer(0.5, self.publish)

    def odom(self, msg):
        self.header = msg.header
        self.poses.append(PoseStamped(header=msg.header, pose=msg.pose.pose))
        self.dirty = True

    def cloud(self, points, header):
        finite = points[np.isfinite(points).all(axis=1)]
        if len(finite):
            keys = np.floor(finite[:, :3] / self.voxel_size).astype(np.int64)
            _, indices = np.unique(keys, axis=0, return_index=True)
            for i in indices:
                key = tuple(keys[i])
                self.voxels[key] = finite[i].copy()
                self.voxels.move_to_end(key)
            while len(self.voxels) > self.max_points:
                self.voxels.popitem(last=False)
        self.header = header
        self.dirty = True

    def publish(self):
        if not self.dirty:
            return
        if self.voxels:
            self.map_pub.publish(cloud_message(np.asarray(list(self.voxels.values())), self.header))
        self.path_pub.publish(PathMsg(header=self.header, poses=list(self.poses)))
        self.dirty = False

    def finish(self):
        self.publish()
        for pub in (self.map_pub, self.path_pub):
            pub.wait_for_all_acked(Duration(seconds=2))


def read_result(directory):
    """Read the binary XYZI PCD and TUM schema written by our capture scripts."""
    with (directory / 'map.pcd').open('rb') as f:
        header = {}
        while True:
            line = f.readline()
            if not line:
                raise ValueError('PCD 缺少 DATA 段')
            parts = line.decode('ascii').strip().split()
            if not parts or parts[0].startswith('#'):
                continue
            header[parts[0]] = parts[1:]
            if parts[0] == 'DATA':
                break
        expected = {'FIELDS': ['x', 'y', 'z', 'intensity'], 'SIZE': ['4']*4,
                    'TYPE': ['F']*4, 'COUNT': ['1']*4, 'DATA': ['binary']}
        if any(header.get(k) != v for k, v in expected.items()):
            raise ValueError('此查看器要求回放/在线脚本输出的 binary XYZI PCD')
        points = np.fromfile(f, dtype='<f4').reshape(-1, 4)
        if len(points) != int(header['POINTS'][0]):
            raise ValueError('PCD 点数与数据长度不匹配')
    trajectory = np.loadtxt(directory / 'trajectory.tum', ndmin=2)
    if not len(points) or trajectory.shape[1] != 8 or not len(trajectory):
        raise ValueError('结果为空或轨迹格式错误')
    if not np.isfinite(points).all() or not np.isfinite(trajectory).all():
        raise ValueError('结果中存在非有限数值')
    return points, trajectory


def main():
    parser = argparse.ArgumentParser(description='VLP-LiDAR-DART：查看已保存的 FAST-LIO 参考轨迹与点云，无需重新运行算法')
    parser.add_argument('result', type=Path, help='包含 map.pcd 和 trajectory.tum 的 session 结果目录')
    parser.add_argument('--no-rviz', action='store_true', help='仅发布显示话题')
    parser.add_argument('--duration', type=float, default=0, help='运行秒数，默认持续到关闭 RViz 或 Ctrl+C')
    args = parser.parse_args()
    if not np.isfinite(args.duration) or args.duration < 0:
        parser.error('--duration 必须为非负有限数')
    points, trajectory = read_result(args.result)
    rclpy.init()
    node = Node('fastlio_result_viewer')
    view = LiveView(node)
    # A static result uses the same frame for map and path, without a TF dependency.
    metadata = args.result / 'metadata.json'
    frame = json.loads(metadata.read_text()).get('map_frame', 'camera_init') if metadata.is_file() else 'camera_init'
    header = Header(frame_id=frame)
    header.stamp = node.get_clock().now().to_msg()
    view.cloud(points, header)
    for row in trajectory:
        pose = PoseStamped(header=header)
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, row[1:4])
        pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = map(float, row[4:8])
        view.poses.append(pose)
    # The final saved body pose supplies a real frame to RViz's TF frame list.
    transform = TransformStamped(header=header, child_frame_id='body')
    last = view.poses[-1].pose
    transform.transform.translation.x = last.position.x
    transform.transform.translation.y = last.position.y
    transform.transform.translation.z = last.position.z
    transform.transform.rotation = last.orientation
    broadcaster = StaticTransformBroadcaster(node)
    broadcaster.sendTransform(transform)
    print(f'读取 {len(points):,} 点、{len(trajectory)} 个位姿：{args.result}', flush=True)
    try:
        with rviz_session(not args.no_rviz, args.result / 'viewer_rviz.log', static_result=True, fixed_frame=frame) as rviz:
            start = time.monotonic()
            while not args.duration or time.monotonic() - start < args.duration:
                rclpy.spin_once(node, timeout_sec=0.1)
                if rviz and rviz.poll() is not None:
                    if rviz.returncode != 0:
                        raise RuntimeError('RViz 启动/运行失败，查看 viewer_rviz.log')
                    break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
