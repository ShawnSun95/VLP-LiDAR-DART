#!/usr/bin/env python3
"""Check registration, state-dependent scheduling and pose-output continuity."""
import unittest
from collections import deque
from concurrent.futures import Future
import io
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fastlio_localization.geometry import FixedMap, descriptor, inverse, transform, voxelize


class RegistrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rng = np.random.default_rng(18)
        wall = rng.uniform([-4, -3, 0], [4, 3, 3], (5000, 3))
        for i in range(3):
            wall[i * 1000:(i + 1) * 1000, i] = [4, -3, 3][i]
        # Asymmetric interior surfaces make the correct orientation distinguishable.
        boxes = rng.uniform([-1.2, .4, .2], [-.7, 1.9, 1.7], (1000, 3))
        boxes[:500, 0] = -1.2; boxes[500:, 2] = 1.7
        points = voxelize(np.vstack((wall[:3000], boxes)), .08)
        positions = np.array([[0., 0., 1.], [1., 1., 1.], [-1., -1., 1.]])
        desc = np.array([descriptor(points - p) for p in positions])
        cls.map = FixedMap(points, positions, desc, np.eye(3))

    def test_global_pose_without_initial_guess(self):
        expected = np.eye(4)
        expected[:3, :3] = Rotation.from_euler('xyz', [4, -3, 126], degrees=True).as_matrix()
        expected[:3, 3] = [1.2, .8, 1.1]
        query = transform(self.map.points, inverse(expected))
        up = expected[:3, :3].T @ [0., 0., 1.]
        before = self.map.points.copy()
        match = self.map.global_match(query, up)
        self.assertTrue(self.map.accepted(match), match.metrics())
        self.assertLess(np.linalg.norm(match.pose[:3, 3] - expected[:3, 3]), .03)
        angle = Rotation.from_matrix(match.pose[:3, :3].T @ expected[:3, :3]).magnitude()
        self.assertLess(angle, np.deg2rad(1))
        np.testing.assert_array_equal(before, self.map.points)

    def test_unrelated_geometry_is_rejected(self):
        rng = np.random.default_rng(44)
        query = rng.normal(size=(2000, 3)) * .25
        match = self.map.global_match(query)
        self.assertFalse(self.map.accepted(match), match.metrics())

    def test_degenerate_plane_is_rejected(self):
        rng = np.random.default_rng(2)
        points = rng.uniform([-3, -3, 0], [3, 3, 0], (2500, 3))
        map_ = FixedMap(points, np.array([[0., 0., 0.]]),
                        np.array([descriptor(points)]), np.eye(3))
        match = map_.track(points, np.eye(4))
        self.assertFalse(map_.accepted(match), match.metrics())


class SchedulingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from fastlio_localization.localizer import Localizer
        from nav_msgs.msg import Odometry
        import yaml
        cls.Localizer = Localizer
        cls.Odometry = Odometry
        config = Path(__file__).resolve().parents[1] / 'config/fixed_map_localization.yaml'
        cls.settings = yaml.safe_load(config.read_text())['/**']['ros__parameters']

    def odom(self, stamp):
        msg = self.Odometry()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
        msg.pose.pose.orientation.w = 1.
        return msg

    def scheduler(self, state='TRACKING', pending=None):
        return SimpleNamespace(settings=dict(self.settings), state=state, pending=pending,
                               correction=np.eye(4), future=None, last_scheduled=10**10,
                               latest_pair=(10**10, self.odom(10**10), object()),
                               pool=Mock(), match=Mock(), up_camera=np.array([0., 0., 1.]),
                               counts={'global_attempts': 0})

    def poll_at(self, node, offset):
        stamp = 10**10 + offset
        node.latest_pair = stamp, self.odom(stamp), object()
        with patch('fastlio_localization.localizer.cloud_array', return_value=np.zeros((300, 4))) as parse:
            self.Localizer.poll(node)
        return parse

    def test_tracking_limits_matching_without_parsing_skipped_clouds(self):
        node = self.scheduler()
        self.poll_at(node, 500_000_000).assert_not_called()
        node.pool.submit.assert_not_called()
        self.poll_at(node, 1_000_000_000).assert_called_once()
        node.pool.submit.assert_called_once()
        self.assertEqual(node.job[3], 'tracking')

    def test_startup_confirmation_and_lost_recovery_keep_fast_interval(self):
        for state, pending, mode in [('INITIALIZING', None, 'global'),
                                     ('INITIALIZING', np.eye(4), 'confirm'),
                                     ('LOST', None, 'global')]:
            with self.subTest(state=state, mode=mode):
                node = self.scheduler(state, pending)
                self.poll_at(node, 400_000_000).assert_not_called()
                self.poll_at(node, 500_000_000).assert_called_once()
                node.pool.submit.assert_called_once()
                self.assertEqual(node.job[3], mode)

    def test_busy_worker_does_not_queue_old_frames(self):
        node = self.scheduler()
        node.future = Future()  # A registration is still running.
        self.poll_at(node, 1_000_000_000).assert_not_called()
        self.poll_at(node, 2_000_000_000).assert_not_called()
        node.pool.submit.assert_not_called()
        node.future = None
        self.poll_at(node, 2_100_000_000)
        node.pool.submit.assert_called_once()
        self.assertEqual(node.job[0], 12_100_000_000)

    def test_legacy_config_keeps_original_interval(self):
        node = self.scheduler()
        node.settings.pop('tracking_matching_interval_s')
        self.poll_at(node, 500_000_000)
        node.pool.submit.assert_called_once()

    def test_pose_publication_remains_10_hz_until_correction_timeout(self):
        node = SimpleNamespace(settings=dict(self.settings), state='TRACKING', correction=np.eye(4),
                               last_match=10**10, last_published=-1, frame='map',
                               counts={'published_poses': 0}, odom_pub=Mock(), broadcaster=Mock(),
                               path=deque(), trajectory=io.StringIO())
        # A single accepted map correction supports every intervening odometry frame.
        for index in range(31):
            self.Localizer.publish_pose(node, self.odom(10**10 + index * 100_000_000))
        self.assertEqual(node.odom_pub.publish.call_count, 31)
        self.assertEqual(node.counts['published_poses'], 31)
        self.Localizer.publish_pose(node, self.odom(13_100_000_000))
        self.assertEqual(node.odom_pub.publish.call_count, 31)
        node.state = 'LOST'
        self.Localizer.publish_pose(node, self.odom(13_200_000_000))
        self.assertEqual(node.odom_pub.publish.call_count, 31)


if __name__ == '__main__':
    unittest.main()
