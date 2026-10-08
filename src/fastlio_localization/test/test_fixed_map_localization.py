#!/usr/bin/env python3
"""Behavior checks: unknown pose recovery, rejection, and map immutability."""
import unittest
from pathlib import Path
import sys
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


if __name__ == '__main__':
    unittest.main()
