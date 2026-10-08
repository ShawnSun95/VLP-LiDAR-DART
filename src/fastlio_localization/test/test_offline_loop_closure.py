"""Check 6-DoF loop correction, frame invariance, false-loop rejection and replay integrity."""
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fastlio_localization.audit_sessions import read_tum
from fastlio_localization.geometry import inverse, transform, voxelize
from fastlio_localization.offline_loop_closure import (
    KeyframeRecorder, corrected_trajectory, detect_loops, optimizer_executable,
    process, read_settings, solve_graph, write_tum)


def room():
    rng = np.random.default_rng(79)
    wall = rng.uniform([-4, -3, 0], [4, 3, 3], (4500, 3))
    for i in range(3):
        wall[i * 1200:(i + 1) * 1200, i] = [4, -3, 3][i]
    box = rng.uniform([-1.2, .4, .2], [-.7, 1.9, 1.7], (1200, 3))
    box[:600, 0] = -1.2; box[600:, 2] = 1.7
    points = voxelize(np.vstack((wall[:3600], box)), .08)
    return np.column_stack((points, np.ones(len(points))))


class OfflineLoopTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.settings = read_settings()
        self.optimizer = optimizer_executable()

    def test_ceres_corrects_drift_and_is_independent_of_world_origin(self):
        truth = np.tile(np.eye(4), (5, 1, 1))
        truth[:, :3, 3] = [[0, 0, 0], [2, 0, 0], [2, 2, 0], [0, 2, 0], [0, 0, 0]]
        raw = truth.copy()
        for i in range(5):
            raw[i, :3, 3] += np.array([.12, -.08, .025]) * i
            raw[i, :3, :3] = Rotation.from_euler('xyz', [i, -.6 * i, 2 * i], degrees=True).as_matrix()
        loop = {'from': 0, 'to': 4, 'measurement': np.eye(4).tolist()}
        settings = dict(self.settings, odometry_translation_sigma_m=.1, odometry_rotation_sigma_deg=2.,
                        loop_translation_sigma_m=.01, loop_rotation_sigma_deg=.2)
        optimized, report = solve_graph(raw, [loop], settings, self.root, self.optimizer)
        self.assertTrue(report['passed'])
        self.assertLess(report['final_cost'], report['initial_cost'])
        self.assertLess(np.linalg.norm(optimized[-1, :3, 3]), .02)
        self.assertLess(Rotation.from_matrix(optimized[-1, :3, :3]).magnitude(), np.deg2rad(.5))
        np.testing.assert_allclose(optimized[0], raw[0], atol=1e-12)
        frame = np.eye(4)
        frame[:3, :3] = Rotation.from_euler('xyz', [20, -15, 130], degrees=True).as_matrix()
        frame[:3, 3] = [6.25, 2.23, 1.01]
        second = self.root / 'transformed'; second.mkdir()
        moved, _ = solve_graph(frame @ raw, [loop], settings, second, self.optimizer)
        np.testing.assert_allclose(moved, frame @ optimized, atol=2e-7)
        knots = np.arange(5, dtype=np.int64) * 10**9 + 1791260000000000000
        dense_stamps = np.array([knots[0], (knots[1] + knots[2]) // 2, knots[-1]])
        corrected = corrected_trajectory(dense_stamps, raw[[0, 1, 4]], knots, raw, optimized)
        np.testing.assert_allclose(corrected[[0, -1]], optimized[[0, -1]], atol=1e-12)

    def test_static_and_unrelated_geometry_do_not_create_loops(self):
        points = room()
        poses = np.tile(np.eye(4), (7, 1, 1))
        stamps = np.arange(7, dtype=np.int64) * 2_000_000_000
        loops, counts = detect_loops([points] * 7, poses, stamps, self.settings, self.root / 'static.jsonl')
        self.assertEqual(loops, [])
        self.assertEqual(counts['candidate_attempts'], 0)
        # A long input gap is not evidence that an adjacent keyframe revisits history.
        gap = np.tile(np.eye(4), (2, 1, 1)); gap[1, 0, 3] = 3.
        loops, counts = detect_loops([points] * 2, gap, np.array([0, 20_000_000_000]),
                                    self.settings, self.root / 'gap.jsonl')
        self.assertEqual(loops, [])
        self.assertEqual(counts['candidate_attempts'], 0)
        poses[:, :3, 3] = [[0, 0, 0], [1, 0, 0], [2, 0, 0], [2, 1, 0], [1, 1, 0], [0, 1, 0], [0, 0, 0]]
        rng = np.random.default_rng(51)
        unrelated = [np.column_stack((rng.normal(size=(2000, 3)) * .2, np.ones(2000))) for _ in poses]
        loops, _ = detect_loops(unrelated, poses, stamps, self.settings, self.root / 'unrelated.jsonl')
        self.assertEqual(loops, [])

    def test_returned_room_scan_produces_geometric_loop_measurement(self):
        world = room()
        truth = np.tile(np.eye(4), (7, 1, 1))
        truth[:, :3, 3] = [[0, 0, 1], [1, 0, 1], [2, 0, 1], [2, 1, 1], [1, 1, 1], [0, 1, 1], [0, 0, 1]]
        scans = []
        for pose in truth:
            scan = world.copy(); scan[:, :3] = transform(world[:, :3], inverse(pose)); scans.append(scan)
        raw = truth.copy()
        raw[:, 0, 3] += np.linspace(0, .3, len(raw))
        stamps = np.arange(len(raw), dtype=np.int64) * 2_000_000_000
        loops, _ = detect_loops(scans, raw, stamps, self.settings, self.root / 'loops.jsonl')
        self.assertTrue(loops)
        self.assertTrue(any(loop['to'] == len(raw) - 1 for loop in loops))
        for loop in loops:
            expected = inverse(truth[loop['from']]) @ truth[loop['to']]
            self.assertLess(np.linalg.norm(np.array(loop['measurement'])[:3, 3] - expected[:3, 3]), .10)
        optimized, _ = solve_graph(raw, loops, self.settings, self.root, self.optimizer)
        self.assertLess(np.linalg.norm(optimized[-1, :3, 3] - optimized[0, :3, 3]), .15)

    def test_capture_pairs_timestamps_preserves_last_scan_and_no_loop_output(self):
        replay = self.root / 'replay'; replay.mkdir()
        points = room()
        stamps = np.arange(3, dtype=np.int64) * 1_000_000_000 + 1791260000000000000
        poses = np.tile(np.eye(4), (3, 1, 1))
        recorder = KeyframeRecorder(replay / 'keyframes', self.settings)
        recorder.cloud(int(stamps[0]), points)
        recorder.odometry(int(stamps[0]), poses[0])
        for stamp, pose in zip(stamps[1:], poses[1:]):
            recorder.odometry(int(stamp), pose)
            recorder.cloud(int(stamp), points)
        counts = recorder.finish()
        self.assertEqual(counts['synchronized_scans'], 3)
        self.assertEqual(counts['unmatched_scans'], 0)
        manifest = json.loads((replay / 'keyframes/manifest.json').read_text())
        self.assertEqual(manifest['frames'][-1]['stamp_ns'], int(stamps[-1]))
        write_tum(replay / 'trajectory.tum', stamps, poses)
        (replay / 'summary.json').write_text('{"passed": true}')
        shutil.copy2(Path(__file__).resolve().parents[3] / 'config/fastlio_mid360_mti710.yaml', replay / 'config.yaml')
        result = process(replay, settings=self.settings, optimizer=self.optimizer)
        self.assertEqual(result['status'], 'no_verified_loop')
        self.assertFalse(result['loop_closure_applied'])
        new_stamps, new_poses = read_tum(replay / 'loop_closure/trajectory.tum')
        np.testing.assert_array_equal(new_stamps, stamps)
        np.testing.assert_array_equal(new_poses, poses)
        self.assertTrue((replay / 'loop_closure/map.npz').is_file())
        with self.assertRaisesRegex(ValueError, 'overwrite'):
            process(replay, optimizer=self.optimizer)
        (replay / 'summary.json').write_text('{"passed": false}')
        with self.assertRaisesRegex(ValueError, 'integrity failed'):
            process(replay, self.root / 'invalid_output', optimizer=self.optimizer)
        self.assertFalse((self.root / 'invalid_output').exists())


if __name__ == '__main__':
    unittest.main()
