#!/usr/bin/env python3
"""Automatically localize FAST-LIO against an immutable fixed point-cloud map."""
import argparse
from collections import OrderedDict, deque
from concurrent.futures import ThreadPoolExecutor
import copy
from datetime import datetime
import json
from pathlib import Path
import signal
import time

import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path as PathMsg
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import Header, String
from tf2_ros import TransformBroadcaster
from scipy.spatial.transform import Rotation
import yaml

from . import config_directory, workspace_directory
from .geometry import inverse, pose_delta, transform, voxelize
from .io import cloud_message, load_map

WS = workspace_directory()


def ros_stamp(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec


def pose_matrix(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    pose[:3, 3] = [p.x, p.y, p.z]
    if not np.isfinite(pose).all():
        raise ValueError('Invalid FAST-LIO odometry')
    return pose


def cloud_array(msg):
    fields = {f.name: f for f in msg.fields}
    if any(n not in fields or fields[n].datatype != 7 for n in ('x', 'y', 'z', 'intensity')):
        raise ValueError('Expected float32 XYZI PointCloud2')
    names = ['x', 'y', 'z', 'intensity']
    dtype = np.dtype({'names': names, 'formats': [('>' if msg.is_bigendian else '<') + 'f4'] * 4,
                      'offsets': [fields[n].offset for n in names], 'itemsize': msg.point_step})
    rows = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                      strides=(msg.row_step, msg.point_step))
    points = np.column_stack([rows[n].ravel() for n in names]).astype(float)
    lengths = np.linalg.norm(points[:, :3], axis=1)
    return points[np.isfinite(points).all(axis=1) & (lengths > .5) & (lengths < 15)]


class Localizer(Node):
    def __init__(self, map_directory, config, output, save_scans=False):
        super().__init__('fixed_map_localizer')
        self.settings = yaml.safe_load(config.read_text())['/**']['ros__parameters']
        quality = {k: v for k, v in self.settings.items() if k in
                   ('min_overlap', 'max_rmse_m', 'max_plane_rmse_m', 'min_geometry_condition', 'max_ambiguity_ratio')}
        self.map, self.metadata = load_map(map_directory, quality)
        if self.metadata['map_frame'] in ('camera_init', 'body'):
            raise ValueError('Map frame must differ from FAST-LIO odometry/body frames')
        self.frame = self.metadata['map_frame']
        self.output = output
        output.mkdir(parents=True, exist_ok=False)
        (output / 'map_metadata.json').write_text(json.dumps(self.metadata, indent=2) + '\n')
        (output / 'config.yaml').write_text(config.read_text())
        self.trajectory = (output / 'trajectory.tum').open('w')
        self.events = (output / 'matches.jsonl').open('w')
        self.save_scans = save_scans
        if save_scans:
            (output / 'scans').mkdir()
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='fixed_map_match')
        self.future = None
        self.job = None
        self.latest_pair = None
        self.latest_odom = None
        self.odoms, self.clouds = OrderedDict(), OrderedDict()
        self.up_samples = []
        self.up_camera = np.array([0., 0., 1.])
        self.correction = self.pending = None
        self.confirmations = self.failures = 0
        self.last_scheduled = self.last_match = self.last_published = -1
        self.state = 'INITIALIZING'
        self.path = deque(maxlen=50000)
        self.last_metrics = None
        self.counts = dict(odometry_input=0, cloud_input=0, synchronized_pairs=0,
                           global_attempts=0, accepted_matches=0, rejected_matches=0,
                           published_poses=0, worker_errors=0, tracking_losses=0)
        view_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(PointCloud2, '/localization/map', view_qos)
        self.path_pub = self.create_publisher(PathMsg, '/localization/path', view_qos)
        self.cloud_pub = self.create_publisher(PointCloud2, '/localization/cloud', 10)
        self.odom_pub = self.create_publisher(Odometry, '/localization/odometry', 100)
        self.status_pub = self.create_publisher(String, '/localization/status', view_qos)
        self.broadcaster = TransformBroadcaster(self)
        self.create_subscription(Odometry, '/Odometry', self.on_odom, 100)
        self.create_subscription(PointCloud2, '/cloud_registered_body', self.on_cloud, 30)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 1000)
        # Poll on wall/steady time so completed work is drained after a bag stops /clock.
        self.create_timer(.05, self.poll, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.map_pub.publish(cloud_message(self.map.points, Header(frame_id=self.frame)))
        self.publish_status()
        self.get_logger().info(f'Loaded {len(self.map.points)} fixed points; automatically searching initial pose')

    def on_imu(self, msg):
        if len(self.up_samples) >= 200:
            return
        g = msg.angular_velocity
        a = msg.linear_acceleration
        if np.linalg.norm([g.x, g.y, g.z]) < .05:
            self.up_samples.append([a.x, a.y, a.z])
            value = np.mean(self.up_samples, axis=0)
            if np.isfinite(value).all() and np.linalg.norm(value) > 5:
                self.up_camera = value / np.linalg.norm(value)

    def on_odom(self, msg):
        if msg.header.frame_id != 'camera_init' or msg.child_frame_id != 'body':
            self.get_logger().error('Expected FAST-LIO camera_init -> body odometry')
            return
        self.counts['odometry_input'] += 1
        self.latest_odom = msg
        stamp = ros_stamp(msg.header)
        self.odoms[stamp] = msg
        while len(self.odoms) > 100:
            self.odoms.popitem(last=False)
        self.pair(stamp)
        self.publish_pose(msg)

    def on_cloud(self, msg):
        if msg.header.frame_id != 'body':
            self.get_logger().error('Matching requires the deskewed IMU/body cloud')
            return
        self.counts['cloud_input'] += 1
        stamp = ros_stamp(msg.header)
        self.clouds[stamp] = msg
        while len(self.clouds) > 30:
            self.clouds.popitem(last=False)
        self.pair(stamp)

    def pair(self, stamp):
        if stamp in self.odoms and stamp in self.clouds:
            odom, cloud = self.odoms.pop(stamp), self.clouds.pop(stamp)
            self.counts['synchronized_pairs'] += 1
            self.latest_pair = (stamp, odom, cloud)

    def publish_pose(self, odom):
        stamp = ros_stamp(odom.header)
        if self.state != 'TRACKING' or self.correction is None or stamp <= self.last_published:
            return
        if stamp - self.last_match > self.settings['correction_timeout_s'] * 1e9:
            return
        pose = self.correction @ pose_matrix(odom)
        output = copy.deepcopy(odom)
        output.header.frame_id = self.frame
        p, q = output.pose.pose.position, output.pose.pose.orientation
        p.x, p.y, p.z = map(float, pose[:3, 3])
        q.x, q.y, q.z, q.w = map(float, Rotation.from_matrix(pose[:3, :3]).as_quat())
        # This is not a calibrated fused covariance: retain frontend covariance
        # and add a conservative map-matching uncertainty floor.
        covariance = np.asarray(odom.pose.covariance).reshape(6, 6)
        rotation = self.correction[:3, :3]
        change = np.zeros((6, 6)); change[:3, :3] = rotation; change[3:, 3:] = rotation
        covariance = change @ covariance @ change.T + np.diag([.05 ** 2] * 3 + [np.deg2rad(2) ** 2] * 3)
        output.pose.covariance = covariance.ravel().tolist()
        self.odom_pub.publish(output)
        tf = TransformStamped(header=Header(stamp=odom.header.stamp, frame_id=self.frame), child_frame_id='camera_init')
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, self.correction[:3, 3])
        quat = Rotation.from_matrix(self.correction[:3, :3]).as_quat()
        tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = map(float, quat)
        self.broadcaster.sendTransform(tf)
        self.path.append(PoseStamped(header=output.header, pose=output.pose.pose))
        values = [*pose[:3, 3], *Rotation.from_matrix(pose[:3, :3]).as_quat()]
        self.trajectory.write(f'{stamp // 10**9}.{stamp % 10**9:09d} ' + ' '.join(f'{v:.9f}' for v in values) + '\n')
        self.last_published = stamp
        self.counts['published_poses'] += 1

    def publish_status(self):
        payload = dict(state=self.state, counts=self.counts, last_match_stamp_ns=self.last_match,
                       metrics=self.last_metrics, map_frame=self.frame,
                       covariance='Frontend covariance plus heuristic registration floor; not calibrated')
        self.status_pub.publish(String(data=json.dumps(payload, allow_nan=False)))
        self.path_pub.publish(PathMsg(header=Header(frame_id=self.frame), poses=list(self.path)))

    def match(self, points, odom_pose, mode, correction, up):
        if mode == 'global':
            return self.map.global_match(points, up)
        return self.map.track(points, correction @ odom_pose)

    def poll(self):
        if self.future is not None and self.future.done():
            stamp, odom, points, mode = self.job
            try:
                fit = self.future.result()
                self.last_metrics = fit.metrics()
                proposed = fit.pose @ inverse(pose_matrix(odom))
                accepted = self.map.accepted(fit)
                if accepted and mode == 'tracking':
                    distance, angle = pose_delta(self.correction, proposed)
                    accepted = distance <= self.settings['max_tracking_correction_m'] and angle <= np.deg2rad(self.settings['max_tracking_correction_deg'])
                if accepted:
                    self.counts['accepted_matches'] += 1
                    self.failures = 0
                    if self.state != 'TRACKING':
                        consistent = self.pending is None
                        if self.pending is not None:
                            distance, angle = pose_delta(self.pending, proposed)
                            consistent = (distance <= self.settings['confirmation_translation_m'] and
                                          angle <= np.deg2rad(self.settings['confirmation_rotation_deg']))
                        self.confirmations = self.confirmations + 1 if consistent else 1
                        self.pending = proposed
                        if self.confirmations >= self.settings['confirmation_frames']:
                            self.state = 'TRACKING'
                            self.get_logger().info(f'Initial pose confirmed: {fit.pose[:3, 3].tolist()}')
                    if self.state == 'TRACKING':
                        self.correction = proposed
                        self.last_match = stamp
                        corrected = points.copy(); corrected[:, :3] = transform(points[:, :3], fit.pose)
                        self.cloud_pub.publish(cloud_message(corrected, Header(stamp=odom.header.stamp, frame_id=self.frame)))
                        if self.latest_odom is not None:
                            self.publish_pose(self.latest_odom)
                else:
                    self.counts['rejected_matches'] += 1
                    if self.state == 'TRACKING':
                        self.failures += 1
                        if self.failures >= self.settings['tracking_failures_before_lost']:
                            self.state = 'LOST'; self.pending = None; self.confirmations = 0
                            self.counts['tracking_losses'] += 1
                            self.get_logger().warning('Map matching lost; automatically restarting global localization')
                    else:
                        self.pending = None; self.confirmations = 0
                event = dict(stamp_ns=stamp, mode=mode, accepted=bool(accepted), state=self.state,
                             pose=fit.pose.tolist(), **fit.metrics())
                self.events.write(json.dumps(event, allow_nan=False) + '\n'); self.events.flush()
                if self.save_scans:
                    np.savez_compressed(self.output / 'scans' / f'{stamp}.npz', points=points,
                                        odom_pose=pose_matrix(odom), up_body=pose_matrix(odom)[:3, :3].T @ self.up_camera)
                self.publish_status()
            except Exception as exc:
                self.counts['worker_errors'] += 1
                self.get_logger().error(f'Map matching failed: {exc}')
            self.future = None; self.job = None
        if self.future is None and self.latest_pair is not None:
            stamp, odom, cloud = self.latest_pair
            mode = 'tracking' if self.state == 'TRACKING' else ('confirm' if self.pending is not None else 'global')
            # Keep startup/recovery responsive while reducing steady-state work.
            # Old config files retain their single-interval behavior.
            interval = (self.settings.get('tracking_matching_interval_s', self.settings['matching_interval_s'])
                        if mode == 'tracking' else self.settings['matching_interval_s'])
            if stamp - self.last_scheduled < interval * 1e9:
                return
            points = cloud_array(cloud)
            if len(points) < 300:
                self.last_scheduled = stamp
                return
            correction = self.correction if mode == 'tracking' else self.pending
            if mode == 'global':
                self.counts['global_attempts'] += 1
            odom_pose = pose_matrix(odom)
            up = odom_pose[:3, :3].T @ self.up_camera
            self.job = (stamp, odom, points, mode)
            self.future = self.pool.submit(self.match, points, odom_pose, mode, correction, up)
            self.last_scheduled = stamp

    def finish(self):
        self.pool.shutdown(wait=True)
        if self.future is not None:
            # Avoid scheduling further work while draining the completed match.
            self.latest_pair = None
            self.poll()
        self.trajectory.close(); self.events.close()
        passed = bool(self.counts['published_poses'] and not self.counts['worker_errors'] and self.state == 'TRACKING')
        summary = dict(passed=passed, final_state=self.state, counts=self.counts,
                       last_metrics=self.last_metrics, last_match_stamp_ns=self.last_match,
                       last_pose_stamp_ns=self.last_published, map_frame=self.frame,
                       map_to_camera_init=self.correction.tolist() if self.correction is not None else None,
                       map_immutable=True, map_source_bag=self.metadata['source_bag'])
        (self.output / 'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False) + '\n')
        return passed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path, default=WS / 'log/fixed_maps/130152_start')
    parser.add_argument('--config', type=Path, default=config_directory() / 'fixed_map_localization.yaml')
    parser.add_argument('--output', type=Path, default=WS / 'log/localization_online' / datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    parser.add_argument('--save-scans', action='store_true', help='Save matching inputs for independent checks')
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    def stop(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop)
    node = None
    try:
        node = Localizer(args.map.resolve(), args.config.resolve(), args.output.resolve(), args.save_scans)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.finish(); node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
