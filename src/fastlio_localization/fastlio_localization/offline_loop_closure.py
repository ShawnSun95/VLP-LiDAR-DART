#!/usr/bin/env python3
"""Detect loops after FAST-LIO replay, optimize with Ceres, and rebuild a fixed map."""
import argparse
from collections import OrderedDict
import json
import os
from pathlib import Path
import subprocess
import time

import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import yaml

from . import config_directory, workspace_directory
from .audit_sessions import read_tum, sha256
from .geometry import (Target, align_directions, descriptor, inverse, pose_delta,
                       transform, voxelize, yaw_proposals)
from .io import load_map, write_pcd


def read_settings(path=None):
    default = yaml.safe_load((config_directory() / 'offline_loop_closure.yaml').read_text())
    values = yaml.safe_load(Path(path).read_text()) if path else {}
    if not isinstance(values, dict) or set(values) - set(default):
        raise ValueError('Invalid/unknown offline loop closure settings')
    default.update(values)
    integer_keys = {'candidate_count', 'submap_neighbors', 'optimizer_iterations', 'map_min_observations'}
    for name, value in default.items():
        if isinstance(value, bool) or not isinstance(value, (float, int)) or not np.isfinite(value):
            raise ValueError(f'Invalid finite numeric parameter: {name}')
        if value < 0 or (value == 0 and name != 'submap_neighbors'):
            raise ValueError(f'Parameter must be positive: {name}')
        if name in integer_keys and int(value) != value:
            raise ValueError(f'Parameter must be an integer: {name}')
        if name in integer_keys:
            default[name] = int(value)
    for name in ('min_overlap', 'max_scan_context_distance', 'max_ambiguity_ratio'):
        if default[name] > 1:
            raise ValueError(f'Parameter must be <= 1: {name}')
    return default


class KeyframeRecorder:
    """Only used by offline replay. Pair exact stamps and persist body-frame scans."""
    def __init__(self, directory, settings):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        self.settings = settings
        self.odoms, self.clouds = OrderedDict(), OrderedDict()
        self.frames = []
        self.last_pair = None
        self.pairs = self.unmatched = 0

    def odometry(self, stamp, pose):
        self.odoms[stamp] = pose
        self._pair(stamp)

    def cloud(self, stamp, points):
        self.clouds[stamp] = points
        self._pair(stamp)

    def _pair(self, stamp):
        if stamp in self.odoms and stamp in self.clouds:
            pose, points = self.odoms.pop(stamp), self.clouds.pop(stamp)
            if self.last_pair is not None and stamp <= self.last_pair[0]:
                raise ValueError('Nonmonotonic synchronized keyframe input')
            self.pairs += 1
            self.last_pair = (stamp, pose, points)
            if not self.frames:
                self._save(stamp, pose, points)
            else:
                distance, angle = pose_delta(np.array(self.frames[-1]['pose']), pose)
                elapsed = (stamp - self.frames[-1]['stamp_ns']) / 1e9
                if (distance >= self.settings['keyframe_translation_m'] or
                    angle >= np.deg2rad(self.settings['keyframe_rotation_deg']) or
                    elapsed >= self.settings['keyframe_interval_s']):
                    self._save(stamp, pose, points)
        for cache in (self.odoms, self.clouds):
            while len(cache) > 200:
                cache.popitem(last=False)
                self.unmatched += 1

    def _save(self, stamp, pose, points):
        if len(points) < 300 or not np.isfinite(points).all() or not np.isfinite(pose).all():
            raise ValueError('Invalid/insufficient keyframe geometry')
        filename = f'{stamp}.npz'
        np.savez_compressed(self.directory / filename, points=points.astype(np.float32),
                            odom_pose=pose, stamp_ns=np.int64(stamp))
        self.frames.append(dict(stamp_ns=stamp, file=filename, pose=pose.tolist(), points=len(points)))

    def finish(self):
        if self.last_pair and (not self.frames or self.last_pair[0] != self.frames[-1]['stamp_ns']):
            self._save(*self.last_pair)
        counts = dict(synchronized_scans=self.pairs, keyframes=len(self.frames),
                      unmatched_scans=self.unmatched + len(self.odoms) + len(self.clouds))
        (self.directory / 'manifest.json').write_text(json.dumps(dict(
            schema_version=1, cloud_frame='body', pose_frame='camera_init',
            counts=counts, settings=self.settings, frames=self.frames), indent=2) + '\n')
        return counts


def optimizer_executable(explicit=None):
    if explicit or os.environ.get('FASTLIO_POSE_GRAPH_OPTIMIZER'):
        path = Path(explicit or os.environ['FASTLIO_POSE_GRAPH_OPTIMIZER']).expanduser().resolve()
    else:
        try:
            from ament_index_python.packages import get_package_prefix
            path = Path(get_package_prefix('fastlio_localization')) / 'lib/fastlio_localization/optimize_pose_graph'
        except (ImportError, LookupError):
            path = workspace_directory() / 'build/fastlio_localization/optimize_pose_graph'
    if not path.is_file() or not os.access(path, os.X_OK):
        raise ValueError('Ceres optimizer not built; build fastlio_localization, source install/setup.bash, '
                         'or specify --optimizer / FASTLIO_POSE_GRAPH_OPTIMIZER')
    return path


def pose_values(pose):
    return [*pose[:3, 3], *Rotation.from_matrix(pose[:3, :3]).as_quat()]


def write_tum(path, stamps, poses):
    with Path(path).open('w') as stream:
        for stamp, pose in zip(stamps, poses):
            stream.write(f'{stamp // 10**9}.{stamp % 10**9:09d} ' +
                         ' '.join(f'{v:.12f}' for v in pose_values(pose)) + '\n')


def solve_graph(poses, loops, settings, directory, optimizer):
    """Edges encode T_i_body_j = inverse(T_world_body_i) @ T_world_body_j."""
    directory = Path(directory)
    edges = [(i, i + 1, False, inverse(poses[i]) @ poses[i + 1]) for i in range(len(poses) - 1)]
    edges += [(loop['from'], loop['to'], True, np.array(loop['measurement'])) for loop in loops]
    with (directory / 'graph.txt').open('w') as stream:
        stream.write(f'FASTLIO_GRAPH_V1 {len(poses)} {len(edges)}\n')
        for i, pose in enumerate(poses):
            stream.write(f'{i} ' + ' '.join(f'{v:.17g}' for v in pose_values(pose)) + '\n')
        for i, j, is_loop, measurement in edges:
            kind = 'loop' if is_loop else 'odometry'
            sigma = [settings[kind + '_translation_sigma_m']] * 3 + [
                np.deg2rad(settings[kind + '_rotation_sigma_deg'])] * 3
            stream.write(f'{i} {j} {int(is_loop)} ' +
                         ' '.join(f'{v:.17g}' for v in [*pose_values(measurement), *sigma]) + '\n')
    if not loops:
        report = dict(passed=True, skipped=True, reason='No geometrically verified loops', first_pose_fixed=True)
        (directory / 'solver.json').write_text(json.dumps(report, indent=2) + '\n')
        with (directory / 'optimized_poses.txt').open('w') as stream:
            for i, pose in enumerate(poses):
                stream.write(f'{i} ' + ' '.join(f'{v:.17g}' for v in pose_values(pose)) + '\n')
        return poses.copy(), report
    with (directory / 'solver.log').open('w') as log:
        subprocess.run([str(optimizer), str(directory / 'graph.txt'), str(directory / 'optimized_poses.txt'),
                        str(directory / 'solver.json'), str(settings['optimizer_iterations']),
                        str(settings['robust_loss_scale'])], stdout=log, stderr=subprocess.STDOUT, check=True)
    values = np.loadtxt(directory / 'optimized_poses.txt', ndmin=2)
    if values.shape != (len(poses), 8) or not np.isfinite(values).all() or not np.array_equal(values[:, 0], np.arange(len(poses))):
        raise ValueError('Invalid Ceres pose output')
    if np.max(np.abs(np.linalg.norm(values[:, 4:], axis=1) - 1)) > 1e-6:
        raise ValueError('Ceres returned invalid quaternions')
    optimized = np.tile(np.eye(4), (len(poses), 1, 1))
    optimized[:, :3, :3] = Rotation.from_quat(values[:, 4:]).as_matrix()
    optimized[:, :3, 3] = values[:, 1:4]
    if max(pose_delta(poses[0], optimized[0])) > 1e-9:
        raise ValueError('Ceres changed the first-pose anchor')
    report = json.loads((directory / 'solver.json').read_text())
    if not report['passed']:
        raise ValueError('Ceres solver rejected the solution')
    return optimized, report


def corrected_trajectory(stamps, raw, key_stamps, original_keys, optimized_keys):
    corrections = np.array([new @ inverse(old) for old, new in zip(original_keys, optimized_keys)])
    # Relative seconds avoid precision loss from epoch-sized float timestamps.
    times = (key_stamps - key_stamps[0]).astype(float) / 1e9
    queries = np.clip((stamps - key_stamps[0]).astype(float) / 1e9, times[0], times[-1])
    rotation = Slerp(times, Rotation.from_matrix(corrections[:, :3, :3]))(queries).as_matrix()
    result = np.tile(np.eye(4), (len(stamps), 1, 1))
    result[:, :3, :3] = rotation
    for axis in range(3):
        result[:, axis, 3] = np.interp(queries, times, corrections[:, axis, 3])
    return result @ raw


def detect_loops(points, poses, stamps, settings, event_path):
    """Scan Context retrieval, historical-submap ICP and bidirectional validation."""
    up = np.array([0., 0., 1.])
    levels = [align_directions(pose[:3, :3].T @ up, up) for pose in poses]
    sources = [voxelize(cloud[:, :3], .15) for cloud in points]
    descriptors = np.array([descriptor(cloud @ level.T) for cloud, level in zip(sources, levels)])
    keys = descriptors.mean(axis=2)
    travel = np.r_[0., np.cumsum(np.linalg.norm(np.diff(poses[:, :3, 3], axis=0), axis=1))]
    loops, target_cache = [], OrderedDict()
    attempts = rejected = 0
    last_accepted = stamps[0] - int(settings['loop_query_interval_s'] * 1e9)
    with Path(event_path).open('w') as events:
        for j in range(1, len(poses)):
            if stamps[j] - last_accepted < settings['loop_query_interval_s'] * 1e9:
                continue
            history = [i for i in range(j) if
                       j - i > settings['submap_neighbors'] + 1 and
                       stamps[j] - stamps[i] >= settings['min_loop_interval_s'] * 1e9 and
                       travel[j] - travel[i] >= settings['min_loop_travel_m'] and
                       np.max(np.linalg.norm(poses[i:j + 1, :3, 3] - poses[i, :3, 3], axis=1)) >= settings['min_loop_excursion_m']]
            if not history:
                continue
            nearest = sorted(history, key=lambda i: np.linalg.norm(keys[i] - keys[j]))[:settings['candidate_count']]
            fits = []
            for i in nearest:
                attempts += 1
                seed_yaws = yaw_proposals(descriptors[i], descriptors[j])
                record = dict(from_index=i, to_index=j, from_stamp_ns=int(stamps[i]), to_stamp_ns=int(stamps[j]),
                              scan_context_distance=seed_yaws[0][0], accepted=False)
                if seed_yaws[0][0] > settings['max_scan_context_distance']:
                    record['reason'] = 'scan_context_distance'
                    events.write(json.dumps(record) + '\n'); rejected += 1
                    continue
                if i not in target_cache:
                    neighbors = range(max(0, i - settings['submap_neighbors']), min(j, i + settings['submap_neighbors'] + 1))
                    submap = np.concatenate([transform(sources[k], inverse(poses[i]) @ poses[k]) for k in neighbors
                                            if stamps[j] - stamps[k] >= settings['min_loop_interval_s'] * 1e9])
                    target_cache[i] = (Target(submap, .35), Target(submap, .10))
                    if len(target_cache) > 20:
                        target_cache.popitem(last=False)
                coarse, fine = target_cache[i]
                guess = inverse(poses[i]) @ poses[j]
                seeds = [guess]
                for _, yaw in seed_yaws:
                    proposal = guess.copy()
                    proposal[:3, :3] = levels[i].T @ Rotation.from_euler('z', yaw).as_matrix() @ levels[j]
                    seeds.append(proposal)
                for seed in seeds:
                    first = coarse.fit(voxelize(sources[j], .35), seed, iterations=25,
                                       max_distance=1.5, point_to_plane=False)
                    match = fine.fit(sources[j], first.pose, iterations=30, max_distance=.6)
                    distance, angle = pose_delta(guess, match.pose)
                    record.update(metrics=match.metrics(), odometry_disagreement_m=distance,
                                  odometry_disagreement_deg=np.degrees(angle))
                    if not (match.overlap >= settings['min_overlap'] and match.rmse <= settings['max_rmse_m'] and
                            match.plane_rmse <= settings['max_plane_rmse_m'] and match.condition >= settings['min_geometry_condition']):
                        record['reason'] = 'geometry_quality'
                    elif distance > settings['max_loop_correction_m'] or angle > np.deg2rad(settings['max_loop_correction_deg']):
                        record['reason'] = 'odometry_disagreement'
                    else:
                        reverse = Target(sources[j], .10).fit(sources[i], inverse(match.pose), max_distance=.6)
                        cycle_distance, cycle_angle = pose_delta(np.eye(4), match.pose @ reverse.pose)
                        record.update(reverse_translation_m=cycle_distance, reverse_rotation_deg=np.degrees(cycle_angle))
                        if (reverse.overlap < settings['min_overlap'] or reverse.rmse > settings['max_rmse_m'] or
                            reverse.plane_rmse > settings['max_plane_rmse_m'] or reverse.condition < settings['min_geometry_condition'] or
                            cycle_distance > settings['max_reverse_translation_m'] or
                            cycle_angle > np.deg2rad(settings['max_reverse_rotation_deg'])):
                            record['reason'] = 'reverse_consistency'
                        else:
                            fits.append((match.score, i, match.pose.copy(), dict(record)))
                            record['reason'] = 'valid_hypothesis'
                    events.write(json.dumps(record, allow_nan=False) + '\n')
                    if record['reason'] != 'valid_hypothesis':
                        rejected += 1
            if not fits:
                continue
            fits.sort(key=lambda fit: fit[0])
            score, i, measurement, record = fits[0]
            world = poses[i] @ measurement
            competing = [fit for fit in fits[1:] if
                         pose_delta(world, poses[fit[1]] @ fit[2])[0] > .5 or
                         pose_delta(world, poses[fit[1]] @ fit[2])[1] > np.deg2rad(15)]
            ratio = score / max(competing[0][0], 1e-9) if competing else 0.
            record['ambiguity_ratio'] = ratio
            if ratio > settings['max_ambiguity_ratio']:
                record['reason'] = 'ambiguous_geometry'
                rejected += 1
            else:
                record.update(accepted=True, reason='accepted', measurement=measurement.tolist())
                loops.append({'from': i, 'to': j, 'measurement': measurement.tolist(), 'metrics': record})
                last_accepted = stamps[j]
                print(f'Loop: {i} -> {j}, overlap={record["metrics"]["overlap"]:.3f}, '
                      f'plane RMSE={record["metrics"]["plane_rmse_m"]:.4f} m', flush=True)
            events.write(json.dumps(record, allow_nan=False) + '\n')
    return loops, dict(candidate_attempts=attempts, rejected_hypotheses=rejected)


def reference_alignment(points, poses, reference_map=None, anchor=None):
    if anchor is not None:
        first = np.eye(4)
        first[:3, :3] = Rotation.from_euler('xyz', anchor[3:], degrees=True).as_matrix()
        first[:3, 3] = anchor[:3]
        return first @ inverse(poses[0]), dict(method='explicit_first_keyframe_body_pose', anchor=list(anchor))
    if reference_map is None:
        return np.eye(4), dict(method='source_camera_init', aligned_to_reference_map=False)
    fixed, metadata = load_map(reference_map)
    if metadata['map_frame'] != 'map':
        raise ValueError('Reference map must use the map frame')
    first = fixed.global_match(points[0], poses[0, :3, :3].T @ [0., 0., 1.])
    if not fixed.accepted(first):
        raise ValueError(f'Reference-map initial alignment failed: {first.metrics()}')
    correction = first.pose @ inverse(poses[0])
    confirm = fixed.track(points[1], correction @ poses[1])
    distance, angle = pose_delta(correction, confirm.pose @ inverse(poses[1]))
    if not fixed.accepted(confirm) or distance > .15 or angle > np.deg2rad(5):
        raise ValueError('Reference-map alignment failed its second-frame confirmation')
    return correction, dict(method='two_scan_reference_map_registration', aligned_to_reference_map=True,
                            reference_map=str(Path(reference_map).resolve()), first_metrics=first.metrics(),
                            confirmation_metrics=confirm.metrics(),
                            reference_map_sha256={p.name: sha256(p) for p in sorted(Path(reference_map).iterdir()) if p.is_file()})


def rebuild_map(points, poses, settings):
    accumulators = {}
    for cloud, pose in zip(points, poses):
        world = cloud.copy()
        world[:, :3] = transform(world[:, :3], pose)
        for point in voxelize(world, settings['map_voxel_m']):
            key = tuple(np.floor(point[:3] / settings['map_voxel_m']).astype(np.int64))
            if key not in accumulators:
                accumulators[key] = [point.copy(), 1]
            else:
                accumulators[key][0] += point
                accumulators[key][1] += 1
    result = np.array([total / observations for total, observations in accumulators.values()
                       if observations >= settings['map_min_observations']], dtype=np.float32)
    if len(result) < 1000:
        raise ValueError('Optimized map has insufficient persistent geometry')
    positions = []
    for pose in poses:
        if not positions or min(np.linalg.norm(pose[:3, 3] - p) for p in positions) >= settings['atlas_spacing_m']:
            positions.append(pose[:3, 3].copy())
    return result, np.array(positions)


def diagnostics(directory, stamps, before, after, keys, loops):
    """Static plots are generated only after replay and optimization have finished."""
    os.environ.setdefault('MPLCONFIGDIR', str(workspace_directory() / 'log/matplotlib'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 3, figsize=(13, 4))
    axes[0].plot(before[:, 0, 3], before[:, 1, 3], color='.6', label='FAST-LIO')
    axes[0].plot(after[:, 0, 3], after[:, 1, 3], color='tab:blue', label='After loop closure')
    for loop in loops:
        pair = keys[[loop['from'], loop['to']], :3, 3]
        axes[0].plot(pair[:, 0], pair[:, 1], 'r--', linewidth=.8, alpha=.6)
    axes[0].set(xlabel='Map x (m)', ylabel='Map y (m)', title='XY trajectory and loop edges')
    axes[0].axis('equal'); axes[0].legend()
    times = (stamps - stamps[0]).astype(float) / 1e9
    correction = np.linalg.norm(after[:, :3, 3] - before[:, :3, 3], axis=1)
    axes[1].plot(times, correction * 100, color='tab:orange')
    axes[1].set(xlabel='Time (s)', ylabel='Position correction (cm)', title='Distributed trajectory correction')
    if loops:
        axes[2].plot([loop['metrics']['odometry_disagreement_m'] * 100 for loop in loops], 'o-', label='Before')
        axes[2].plot([loop['postfit_translation_m'] * 100 for loop in loops], 'o-', label='After')
        axes[2].legend()
    else:
        axes[2].text(.5, .5, 'No verified loop', ha='center', va='center', transform=axes[2].transAxes)
    axes[2].set(xlabel='Accepted loop index', ylabel='Loop residual (cm)', title='Relative translation consistency')
    for axis in axes:
        axis.grid(alpha=.2)
    fig.tight_layout()
    for extension in ('png', 'pdf'):
        fig.savefig(Path(directory) / f'diagnostics.{extension}', dpi=180)
    plt.close(fig)


def process(replay, output=None, settings=None, optimizer=None, reference_map=None, anchor=None, scans=None):
    replay = Path(replay).expanduser().resolve()
    output = Path(output or replay / 'loop_closure').expanduser().resolve()
    if output.exists():
        raise ValueError(f'Refusing to overwrite loop closure output: {output}')
    settings = settings or read_settings()
    optimizer = optimizer_executable(optimizer)
    summary = json.loads((replay / 'summary.json').read_text())
    if not summary.get('passed'):
        raise ValueError('Frontend replay integrity failed; refusing loop closure on incomplete input')
    stamps, raw = read_tum(replay / 'trajectory.tum')
    directory = Path(scans).resolve() if scans else replay / 'keyframes'
    manifest_path = directory / 'manifest.json'
    if not scans:
        manifest = json.loads(manifest_path.read_text())
        if manifest.get('schema_version') != 1 or manifest.get('cloud_frame') != 'body' or manifest.get('pose_frame') != 'camera_init':
            raise ValueError('Unsupported keyframe manifest')
        if manifest['counts']['unmatched_scans'] or manifest['counts']['synchronized_scans'] != len(stamps):
            raise ValueError('Incomplete synchronized body-cloud capture')
        paths = [directory / frame['file'] for frame in manifest['frames']]
    else:
        paths = sorted(directory.glob('*.npz'))
    if len(paths) < 2:
        raise ValueError('At least two keyframes are required; replay with --loop-closure')
    key_stamps, key_poses, points = [], [], []
    source_hashes = {}
    for path in paths:
        stamp = int(path.stem)
        with np.load(path, allow_pickle=False) as frame:
            cloud, pose = frame['points'].astype(float), frame['odom_pose'].copy()
        index = np.searchsorted(stamps, stamp)
        if index >= len(stamps) or stamps[index] != stamp or pose.shape != (4, 4) or not np.allclose(pose, raw[index], atol=2e-8, rtol=0):
            raise ValueError(f'Keyframe pose/time differs from raw frontend trajectory: {path}')
        if cloud.ndim != 2 or cloud.shape[1] != 4 or len(cloud) < 300 or not np.isfinite(cloud).all():
            raise ValueError(f'Invalid keyframe point cloud: {path}')
        key_stamps.append(stamp); key_poses.append(pose); points.append(cloud)
        source_hashes[path.name] = sha256(path)
    key_stamps, key_poses = np.array(key_stamps, dtype=np.int64), np.array(key_poses)
    if np.any(np.diff(key_stamps) <= 0):
        raise ValueError('Nonmonotonic keyframe stamps')
    if not scans and (key_stamps[0] != stamps[0] or key_stamps[-1] != stamps[-1]):
        raise ValueError('Keyframes do not cover both ends of the frontend trajectory')
    output.mkdir(parents=True, exist_ok=False)
    started = time.monotonic()
    try:
        (output / 'config.yaml').write_text(yaml.safe_dump(settings, sort_keys=False))
        alignment, alignment_info = reference_alignment(points, key_poses, reference_map, anchor)
        loops, counts = detect_loops(points, key_poses, key_stamps, settings, output / 'loop_candidates.jsonl')
        (output / 'loops.json').write_text(json.dumps(loops, indent=2) + '\n')
        initial = alignment @ key_poses
        optimized, solver = solve_graph(initial, loops, settings, output, optimizer)
        # A robust loss reduces influence; it does not prove a false loop is safe.
        # Remove inconsistent edges and re-solve from the original odometry graph.
        discarded = []
        while loops:
            retained = []
            for loop in loops:
                distance, angle = pose_delta(np.array(loop['measurement']),
                                             inverse(optimized[loop['from']]) @ optimized[loop['to']])
                loop['postfit_translation_m'], loop['postfit_rotation_deg'] = distance, np.degrees(angle)
                if distance > settings['max_postfit_loop_translation_m'] or angle > np.deg2rad(settings['max_postfit_loop_rotation_deg']):
                    discarded.append(loop)
                else:
                    retained.append(loop)
            if len(retained) == len(loops):
                break
            loops = retained
            optimized, solver = solve_graph(initial, loops, settings, output, optimizer)
        trajectory = corrected_trajectory(stamps, raw, key_stamps, key_poses, optimized) if loops else alignment @ raw
        write_tum(output / 'trajectory.tum', stamps, trajectory)
        write_tum(output / 'keyframes_before.tum', key_stamps, initial)
        write_tum(output / 'keyframes_optimized.tum', key_stamps, optimized)
        (output / 'loops.json').write_text(json.dumps(loops, indent=2) + '\n')
        (output / 'discarded_loops.json').write_text(json.dumps(discarded, indent=2) + '\n')
        map_points, positions = rebuild_map(points, optimized, settings)
        level = align_directions([0., 0., 1.], alignment[:3, :3] @ [0., 0., 1.])
        atlas = np.array([descriptor((map_points[:, :3] - p) @ level) for p in positions])
        write_pcd(output / 'map.pcd', map_points)
        np.savez_compressed(output / 'map.npz', points=map_points, atlas_positions=positions,
                            atlas_descriptors=atlas, level_rotation=level)
        corrections = [pose_delta(a, b) for a, b in zip(initial, optimized)]
        config_path = replay / 'config.yaml'
        frontend = yaml.safe_load(config_path.read_text())['/**']['ros__parameters']['mapping']
        metadata = dict(schema_version=1, map_frame='map', body_frame='body', body_origin='Xsens IMU origin',
                        anchor_matrix=optimized[0].tolist(), anchor_position_m=optimized[0, :3, 3].tolist(),
                        anchor_rpy_deg=Rotation.from_matrix(optimized[0, :3, :3]).as_euler('xyz', degrees=True).tolist(),
                        anchor_stamp_ns=int(key_stamps[0]), up_map=(alignment[:3, :3] @ [0., 0., 1.]).tolist(),
                        source_replay=str(replay), source_trajectory_sha256=sha256(replay / 'trajectory.tum'),
                        source_bag=summary.get('bag'),
                        source_bag_sha256={p.name: sha256(p) for p in sorted(Path(summary['bag']).glob('*.db3'))} if summary.get('bag') else {},
                        source_keyframe_sha256=source_hashes, source_config_sha256=sha256(config_path),
                        points=len(map_points), voxel_size_m=settings['map_voxel_m'], atlas_viewpoints=len(positions),
                        scan_count=len(points), loop_closure_applied=bool(loops), accepted_loops=len(loops),
                        first_pose_fixed=True, reference_alignment=alignment_info,
                        lidar_to_imu_rotation=np.array(frontend['extrinsic_R']).reshape(3, 3).tolist(),
                        lidar_to_imu_translation_m=frontend['extrinsic_T'],
                        method='Scan Context, historical-submap bidirectional ICP, robust Ceres 6-DoF pose graph',
                        limitations=['Constraint weights are heuristic, not calibrated covariances.',
                                     'Full trajectory uses interpolated graph corrections, not a new IMU/LIO estimate.',
                                     'Map is rebuilt from optimized body-frame keyframes, not every original scan.'])
        (output / 'metadata.json').write_text(json.dumps(metadata, indent=2, allow_nan=False) + '\n')
        result = dict(passed=True, offline_only=True, replay=str(replay), output=str(output),
                      keyframes=len(points), trajectory_poses=len(stamps), map_points=len(map_points),
                      accepted_loops=len(loops), discarded_loops=len(discarded), loop_closure_applied=bool(loops),
                      status='optimized' if loops else 'no_verified_loop', solver=solver, **counts,
                      maximum_translation_correction_m=max(v[0] for v in corrections),
                      maximum_rotation_correction_deg=np.degrees(max(v[1] for v in corrections)),
                      reference_alignment=alignment_info, elapsed_s=time.monotonic() - started)
        diagnostics(output, stamps, alignment @ raw, trajectory, optimized, loops)
        result['elapsed_s'] = time.monotonic() - started
        (output / 'summary.json').write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
        print(json.dumps({k: result[k] for k in ('status', 'keyframes', 'accepted_loops', 'map_points', 'elapsed_s')}, indent=2), flush=True)
        return result
    except (Exception, KeyboardInterrupt) as error:
        (output / 'summary.json').write_text(json.dumps(dict(passed=False, error=str(error)), indent=2) + '\n')
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('replay', type=Path, help='One completed FAST-LIO replay directory')
    parser.add_argument('--output', type=Path, help='New output directory; default <replay>/loop_closure')
    parser.add_argument('--config', type=Path, default=config_directory() / 'offline_loop_closure.yaml')
    parser.add_argument('--optimizer', type=Path, help='Explicit C++/Ceres optimizer executable')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--reference-map', type=Path, help='Align map axes to the existing fixed map using two scans')
    group.add_argument('--anchor', nargs=6, type=float, help='First keyframe body xyz/RPY in metres/degrees')
    parser.add_argument('--scans', type=Path, help='Use existing body-frame NPZ snapshots instead of a replay manifest')
    args = parser.parse_args()
    if args.anchor is not None and not np.isfinite(args.anchor).all():
        parser.error('Anchor must be finite')
    try:
        process(args.replay, args.output, read_settings(args.config), args.optimizer,
                args.reference_map, args.anchor, args.scans)
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        parser.exit(1, f'Offline loop closure failed: {error}\n')


if __name__ == '__main__':
    main()
