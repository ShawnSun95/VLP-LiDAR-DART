#!/usr/bin/env python3
"""Build a stationary fixed map, anchored at the supplied IMU/body start pose."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
import yaml

from . import workspace_directory
from .geometry import Target, align_directions, descriptor, pose_delta, transform, voxelize
from .io import GyroDeskew, livox_cloud, messages, read_imu, write_pcd

WS = workspace_directory()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', nargs='?', type=Path,
                        default=WS / 'log/sessions/20261006_130152_jy1tqs58/rosbag')
    parser.add_argument('--output', type=Path, default=WS / 'log/fixed_maps/130152_start')
    parser.add_argument('--seconds', type=float, default=2.)
    parser.add_argument('--start-offset', type=float, default=0.)
    parser.add_argument('--anchor', nargs=6, type=float, default=[6.25, 2.23, 1.01, 0., 0., 0.],
                        metavar=('X', 'Y', 'Z', 'ROLL', 'PITCH', 'YAW'), help='IMU/body pose in map; meters and degrees')
    parser.add_argument('--config', type=Path, default=WS / 'config/fastlio_mid360_mti710.yaml')
    parser.add_argument('--voxel-size', type=float, default=.05)
    args = parser.parse_args()
    if not np.isfinite([args.seconds, args.start_offset, args.voxel_size, *args.anchor]).all() or args.seconds <= 0 or args.start_offset < 0 or args.voxel_size <= 0:
        parser.error('Times, pose and voxel size must be finite and valid')
    start = time.monotonic()
    scans = []
    first_ns = None
    for _, data in messages(args.bag, '/livox/lidar'):
        base, cloud, offsets, frame = livox_cloud(data)
        if first_ns is None:
            first_ns = base
        if base < first_ns + int(args.start_offset * 1e9):
            continue
        if not scans:
            selected_start = base
        if base >= selected_start + int(args.seconds * 1e9) - 10_000_000:
            break
        scans.append((base, cloud, offsets))
    if len(scans) < 5:
        raise ValueError('At least five complete stationary scans are required')
    gaps = np.diff([s[0] for s in scans]) / 1e9
    if np.any(gaps <= 0) or np.max(gaps) > .2:
        raise ValueError('Map-building scan interval has gaps or nonmonotonic timestamps')
    end_ns = max(base + int(offsets.max()) for base, _, offsets in scans)
    imu = read_imu(args.bag)
    deskew = GyroDeskew(imu, selected_start, end_ns)
    config = yaml.safe_load(args.config.read_text())['/**']['ros__parameters']['mapping']
    rotation = np.asarray(config['extrinsic_R']).reshape(3, 3)
    translation = np.asarray(config['extrinsic_T'])
    anchor = np.eye(4)
    anchor[:3, :3] = Rotation.from_euler('xyz', args.anchor[3:], degrees=True).as_matrix()
    anchor[:3, 3] = args.anchor[:3]
    aligned = []
    registrations = []
    target = None
    for index, (base, points, offsets) in enumerate(scans):
        points = points.copy()
        body = points[:, :3] @ rotation.T + translation
        points[:, :3] = deskew.to_reference(body, base + offsets)
        pose = np.eye(4)
        if target is not None:
            fit = target.fit(voxelize(points[:, :3], .12), pose, max_distance=.3)
            distance, angle = pose_delta(pose, fit.pose)
            if distance > .08 or angle > np.deg2rad(2) or fit.overlap < .7 or fit.rmse > .10 or fit.condition < 1e-4:
                raise ValueError(f'Scan {index} fails stationary registration: {fit.metrics()}, motion={distance:.3f} m/{np.degrees(angle):.2f} deg')
            pose = fit.pose
            registrations.append(dict(scan=index, stamp_ns=base, correction_translation_m=distance,
                                      correction_rotation_deg=np.degrees(angle), **fit.metrics()))
        points[:, :3] = transform(points[:, :3], pose)
        aligned.append(points)
        if index % 3 == 0:
            target = Target(np.concatenate(aligned), .10)
    # Discard voxels seen in only one scan, reducing transient returns.
    all_points = np.concatenate(aligned)
    keys = np.floor(all_points[:, :3] / args.voxel_size).astype(np.int64)
    unique, group, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    labels = np.concatenate([np.full(len(p), i) for i, p in enumerate(aligned)])
    observed_pairs = np.unique(np.column_stack((group, labels)), axis=0)
    observations = np.bincount(observed_pairs[:, 0], minlength=len(unique))
    points = np.zeros((len(unique), 4)); np.add.at(points, group, all_points)
    points /= counts[:, None]
    points = points[observations >= 2]
    points[:, :3] = transform(points[:, :3], anchor)
    if len(points) < 1000:
        raise ValueError('Insufficient persistent structure in the fixed map')
    up_map = anchor[:3, :3] @ deskew.up
    level_rotation = align_directions([0., 0., 1.], up_map)
    # Virtual viewpoints index the immutable geometry; they are retrieval seeds,
    # never accepted poses without subsequent full geometric registration.
    low, high = np.quantile(points[:, :2], [.01, .99], axis=0)
    positions = [anchor[:3, 3].copy()]
    tree = cKDTree(points[:, :3])
    for x in np.arange(low[0] + .5, high[0] - .3, 1.):
        for y in np.arange(low[1] + .5, high[1] - .3, 1.):
            candidate = np.array([x, y, args.anchor[2]])
            if tree.query(candidate)[0] > .4:
                positions.append(candidate)
    positions = np.array(positions)
    desc = np.array([descriptor((points[:, :3] - position) @ level_rotation) for position in positions])
    output = args.output.expanduser().resolve()
    output.mkdir(parents=True, exist_ok=False)
    write_pcd(output / 'map.pcd', points)
    np.savez_compressed(output / 'map.npz', points=points.astype(np.float32), atlas_positions=positions,
                        atlas_descriptors=desc, level_rotation=level_rotation)
    hashes = {}
    for path in sorted(args.bag.glob('*.db3')):
        h = hashlib.sha256()
        with path.open('rb') as source:
            for block in iter(lambda: source.read(4 * 1024 * 1024), b''):
                h.update(block)
        hashes[path.name] = h.hexdigest()
    metadata = dict(schema_version=1, map_frame='map', body_frame='body', body_origin='Xsens IMU origin',
                    anchor_position_m=args.anchor[:3], anchor_rpy_deg=args.anchor[3:], anchor_matrix=anchor.tolist(),
                    anchor_stamp_ns=selected_start, source_bag=str(args.bag.resolve()), source_bag_sha256=hashes,
                    scan_count=len(scans), end_stamp_ns=end_ns, points=len(points), voxel_size_m=args.voxel_size,
                    requested_interval_s=args.seconds, actual_interval_s=(end_ns - selected_start) / 1e9,
                    lidar_to_imu_rotation=rotation.tolist(), lidar_to_imu_translation_m=translation.tolist(),
                    up_map=up_map.tolist(), gyro_bias_rad_s=deskew.bias.tolist(),
                    residual_gyro_p95_rad_s=deskew.gyro_p95, accelerometer_std_m_s2=deskew.acc_std.tolist(),
                    registrations=registrations, atlas_viewpoints=len(positions), elapsed_s=time.monotonic() - start,
                    method='Stationary scan accumulation, gyro rotational deskew, cross-scan point-to-plane registration',
                    reference='https://github.com/gisbi-kim/FAST_LIO_SLAM',
                    limitations=['No loop closure/pose graph optimization is applied to this stationary fixed map.',
                                 'Gyro deskew does not model intra-scan translation.',
                                 'User anchor defines the map frame; no VLP measurement is fused.',
                                 'Virtual Scan Context viewpoints only propose registration hypotheses.'])
    (output / 'metadata.json').write_text(json.dumps(metadata, indent=2) + '\n')
    print(json.dumps({k: metadata[k] for k in ('source_bag', 'scan_count', 'points', 'anchor_position_m', 'anchor_rpy_deg', 'atlas_viewpoints', 'elapsed_s')}, indent=2), flush=True)
    print(f'Fixed map: {output}', flush=True)


if __name__ == '__main__':
    main()
