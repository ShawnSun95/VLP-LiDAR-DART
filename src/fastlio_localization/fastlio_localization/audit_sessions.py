#!/usr/bin/env python3
"""Audit frame consistency across fixed-map replays without changing trajectories."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from . import workspace_directory
from .geometry import inverse, pose_delta

WS = workspace_directory()
PD_LEVER = np.array([.032, .100, -.005])  # Original Xsens IMU body xyz, metres.


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(4 * 1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def read_tum(path):
    lines = [line.split() for line in path.read_text().splitlines() if line.strip() and not line.startswith('#')]
    if not lines or any(len(line) != 8 for line in lines):
        raise ValueError(f'Invalid/empty TUM trajectory: {path}')
    stamps = []
    for line in lines:
        seconds, _, fraction = line[0].partition('.')
        stamps.append(int(seconds) * 10**9 + int(fraction.ljust(9, '0')[:9]))
    stamps = np.array(stamps, dtype=np.int64)
    values = np.array([line[1:] for line in lines], dtype=float)
    if not np.isfinite(values).all() or np.any(np.diff(stamps) <= 0):
        raise ValueError(f'Invalid values or nonmonotonic trajectory: {path}')
    if np.max(np.abs(np.linalg.norm(values[:, 3:], axis=1) - 1)) > 1e-5:
        raise ValueError(f'Invalid quaternion: {path}')
    poses = np.tile(np.eye(4), (len(values), 1, 1))
    poses[:, :3, :3] = Rotation.from_quat(values[:, 3:]).as_matrix()
    poses[:, :3, 3] = values[:, :3]
    return stamps, poses


def at_stamp(stamps, poses, stamp):
    index = int(np.argmin(np.abs(stamps - stamp)))
    if abs(int(stamps[index]) - stamp) > 1000:
        raise ValueError(f'No corresponding frontend pose for match at {stamp}')
    return poses[index]


def pose_values(pose):
    return dict(position_m=pose[:3, 3].tolist(),
                rpy_deg=Rotation.from_matrix(pose[:3, :3]).as_euler('xyz', degrees=True).tolist())


def stats(values):
    values = np.asarray(values, dtype=float)
    if not len(values):
        return None
    return dict(median=float(np.median(values)), p95=float(np.quantile(values, .95)),
                min=float(np.min(values)), max=float(np.max(values)))


def vlp_samples(session, stamps, poses):
    path = WS / 'log/sessions' / session / 'rosbag/vlp_position_rss_1hz.txt'
    if not path.exists():
        return None
    if len(stamps) < 2:
        return np.empty(0), np.empty((0, 3)), np.empty((0, 3))
    values = np.loadtxt(path, ndmin=2)
    # These columns preserve /vlp/position ENU; only exported INS initpos is NEU.
    # Exported timestamps already refer to the FFT midpoint: do not shift again.
    times = (stamps - stamps[0]) / 1e9
    query = values[:, 0] - int(stamps[0]) / 1e9
    right = np.searchsorted(times, query, side='right')
    left = np.clip(right - 1, 0, len(times) - 1)
    right = np.clip(right, 0, len(times) - 1)
    valid = ((query >= times[0]) & (query <= times[-1]) & np.isfinite(values[:, :4]).all(axis=1)
             & (times[right] - times[left] <= .3))
    query, vlp = query[valid], values[valid, 1:4]
    if not len(query):
        return query, np.empty((0, 3)), vlp
    position = np.column_stack([np.interp(query, times, poses[:, i, 3]) for i in range(3)])
    attitude = Slerp(times, Rotation.from_matrix(poses[:, :3, :3]))(query)
    predicted = position + attitude.apply(PD_LEVER)
    return query, predicted, vlp


def compare_vlp(session, stamps, poses):
    samples = vlp_samples(session, stamps, poses)
    if samples is None:
        return dict(available=False)
    query, predicted, vlp = samples
    if len(query) < 3:
        return dict(available=True, samples=len(query), sufficient_samples=False)
    delta = predicted - vlp
    a, b = predicted[:, :2] - predicted[:, :2].mean(axis=0), vlp[:, :2] - vlp[:, :2].mean(axis=0)
    span = float(np.linalg.norm(np.ptp(predicted[:, :2], axis=0)))
    horizontal_rms = float(np.sqrt(np.mean(np.sum(a * a, axis=1))))
    enough_motion = len(query) >= 8 and span > 1. and horizontal_rms > .3
    yaw, correlation, fitted_rmse = None, None, None
    if enough_motion:
        dot = float(np.sum(a * b))
        cross = float(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]))
        yaw = float(np.degrees(np.arctan2(cross, dot)))
        correlation = dot / max(float(np.linalg.norm(a) * np.linalg.norm(b)), 1e-12)
        centered_prediction = predicted - predicted.mean(axis=0)
        centered_vlp = vlp - vlp.mean(axis=0)
        fitted_error = Rotation.from_euler('z', yaw, degrees=True).apply(centered_prediction) - centered_vlp
        fitted_rmse = float(np.sqrt(np.mean(np.sum(fitted_error**2, axis=1))))
    return dict(available=True, samples=len(query), sufficient_samples=True,
                position_columns='Raw ENU x,y,z; no NEU swap',
                timestamp='Already FFT-midpoint corrected by the VLP exporter',
                pd_lever_body_m=PD_LEVER.tolist(),
                direct_3d_rmse_m=float(np.sqrt(np.mean(np.sum(delta**2, axis=1)))),
                direct_xyz_rmse_m=np.sqrt(np.mean(delta**2, axis=0)).tolist(),
                mean_lidar_pd_minus_vlp_m=delta.mean(axis=0).tolist(),
                horizontal_span_m=span, horizontal_rms_motion_m=horizontal_rms,
                sufficient_motion_for_heading_check=enough_motion,
                centered_heading_fit_deg=yaw, centered_xy_correlation=correlation,
                diagnostic_rmse_after_yaw_translation_fit_m=fitted_rmse,
                note='Independent consistency diagnostic only; VLP is not ground truth and no fitted transform is applied')


def audit_session(path, metadata):
    parent = path.parent.parent
    frontend = json.loads((parent / 'summary.json').read_text())
    summary = json.loads(path.read_text())
    copied_map = json.loads((path.parent / 'map_metadata.json').read_text())
    if copied_map != metadata:
        raise ValueError(f'Replay used different map metadata: {parent}')
    stamps, raw = read_tum(parent / 'trajectory.tum')
    local_stamps, localized = read_tum(path.parent / 'trajectory.tum')
    events = [json.loads(line) for line in (path.parent / 'matches.jsonl').read_text().splitlines()]
    accepted = [event for event in events if event['accepted']]
    first = next(event for event in accepted if event['mode'] == 'global')
    confirmation = next(event for event in accepted if event['state'] == 'TRACKING')
    initial = np.array(confirmation['pose']) @ inverse(at_stamp(stamps, raw, confirmation['stamp_ns']))
    first_usable_pose = initial @ raw[0]
    final = np.asarray(summary['map_to_camera_init'])
    distance, angle = pose_delta(initial, final)
    anchor = np.asarray(metadata['anchor_matrix'])
    anchor_distance, anchor_angle = pose_delta(anchor, first_usable_pose)
    timing = [event['elapsed_s'] * 1000 for event in accepted if event['mode'] == 'tracking']
    # Ensure map outputs correspond to the frontend timestamps, not an independently resampled path.
    if not np.isin(local_stamps, stamps).all():
        raise ValueError(f'Localized timestamps differ from frontend: {parent}')
    passed = bool(frontend['passed'] and frontend.get('localization_reached_last_lidar') and summary['passed'])
    normalized = 'normalized_bags' in Path(frontend['bag']).parts
    row = dict(session=parent.name, result_directory=str(parent), passed=passed,
               input_bag=frontend['bag'], schedule_normalized_copy=normalized,
               input_counts=frontend['expected'], frontend_poses=len(raw), localized_poses=len(localized),
               first_frontend_stamp_ns=int(stamps[0]),
               global_match_stamp_ns=first['stamp_ns'], global_match_pose=pose_values(np.array(first['pose'])),
               first_usable_pose_in_map=pose_values(first_usable_pose),
               confirmed_match_pose=pose_values(np.array(confirmation['pose'])),
               confirmed_stamp_ns=confirmation['stamp_ns'],
               confirmation_delay_from_first_frontend_s=(confirmation['stamp_ns'] - int(stamps[0])) / 1e9,
               initial_map_to_camera_init=initial.tolist(), final_map_to_camera_init=final.tolist(),
               initial_frame_transform=pose_values(initial), final_frame_transform=pose_values(final),
               correction_change_m=distance, correction_change_deg=float(np.degrees(angle)),
               first_usable_pose_distance_from_anchor_m=anchor_distance,
               first_usable_pose_rotation_from_anchor_deg=float(np.degrees(anchor_angle)),
               counts=summary['counts'], global_search_time_ms=first['elapsed_s'] * 1000,
               tracking_time_ms=stats(timing),
               nn_rmse_m=stats([event['rmse_m'] for event in accepted]),
               plane_rmse_m=stats([event['plane_rmse_m'] for event in accepted]),
               overlap=stats([event['overlap'] for event in accepted]),
               localized_position_min_m=localized[:, :3, 3].min(axis=0).tolist(),
               localized_position_max_m=localized[:, :3, 3].max(axis=0).tolist(),
               vlp=compare_vlp(parent.name, local_stamps, localized))
    return row, localized[:, :3, 3]


def plot_results(output, points, rows, trajectories, anchor):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    colors = plt.get_cmap('tab20')
    fig, axes = plt.subplots(1, 2, figsize=(14, 6.5), gridspec_kw={'width_ratios': [1.8, 1]})
    axes[0].scatter(points[::3, 0], points[::3, 1], s=.4, c='0.7', alpha=.4, rasterized=True)
    for index, (row, trajectory) in enumerate(zip(rows, trajectories)):
        color = colors(index)
        label = row['session'].split('_')[0][-4:] + '/' + row['session'].split('_')[1]
        axes[0].plot(trajectory[:, 0], trajectory[:, 1], linewidth=1.1, color=color, label=label)
        position = row['first_usable_pose_in_map']['position_m']
        axes[1].scatter((position[0] - anchor[0]) * 100, (position[1] - anchor[1]) * 100, color=color, s=25)
        axes[1].annotate(label, ((position[0] - anchor[0]) * 100, (position[1] - anchor[1]) * 100),
                         xytext=(4, 3), textcoords='offset points', fontsize=7, color=color)
    axes[0].scatter(anchor[0], anchor[1], marker='*', s=120, c='black', label='User anchor')
    axes[0].set(title=f'{len(rows)} sessions localized in the same immutable map', xlabel='Map x (m)', ylabel='Map y (m)')
    axes[0].legend(loc='upper left', fontsize=7, ncol=2)
    axes[1].scatter(0, 0, marker='*', s=120, c='black')
    axes[1].set(title='Estimated starts relative to the user anchor', xlabel='Delta x (cm)', ylabel='Delta y (cm)')
    for ax in axes:
        ax.set_aspect('equal', adjustable='datalim')
        ax.grid(alpha=.2)
    fig.tight_layout()
    for suffix in ('png', 'pdf'):
        fig.savefig(output / f'coordinate_consistency.{suffix}', dpi=180)
    plt.close(fig)
    selected = [row for row in rows if row['session'] in
                ('20261004_172802_5lc19dt3', '20261004_173027_z4iutlxt', '20261006_130152_jy1tqs58')]
    if not selected:
        return
    fig, axes = plt.subplots(2, len(selected), figsize=(5 * len(selected), 8), squeeze=False)
    for index, row in enumerate(selected):
        stamps, poses = read_tum(Path(row['result_directory']) / 'localization/trajectory.tum')
        samples = vlp_samples(row['session'], stamps, poses)
        if samples is None:
            continue
        query, predicted, vlp = samples
        ax = axes[0, index]
        ax.plot(predicted[:, 0], predicted[:, 1], '-o', color='tab:blue', markersize=2, label='LiDAR: IMU + PD lever')
        ax.plot(vlp[:, 0], vlp[:, 1], '-o', color='tab:orange', markersize=2, label='VLP (raw ENU)')
        for a, b in zip(predicted, vlp):
            ax.plot([a[0], b[0]], [a[1], b[1]], color='.7', linewidth=.5)
        ax.set(title=row['session'], xlabel='Map/ENU x (m)', ylabel='Map/ENU y (m)')
        ax.set_aspect('equal', adjustable='datalim')
        ax.legend(fontsize=8)
        ax = axes[1, index]
        for axis, name in enumerate(('x', 'y', 'z')):
            ax.plot(query, predicted[:, axis] - vlp[:, axis], label=name)
        ax.set(title=f"Direct 3D RMSE: {row['vlp']['direct_3d_rmse_m']:.3f} m",
               xlabel='Seconds from first localized output', ylabel='LiDAR PD minus VLP (m)')
        ax.legend()
    for ax in axes.ravel():
        ax.grid(alpha=.2)
    fig.tight_layout()
    for suffix in ('png', 'pdf'):
        fig.savefig(output / f'vlp_comparison.{suffix}', dpi=180)
    plt.close(fig)


def write_report(output, audit):
    rows = audit['sessions']
    lines = ['# 固定地图与跨 session 坐标系检查', '',
             f"地图：`{audit['map_directory']}`，{audit['map_points']} 点。用户指定 IMU/body 起点 `[6.25, 2.23, 1.01]` m，RPY `[0, 0, 0]`°。", '',
             f"完成 {len(rows)} 组完整回放，通过 {sum(row['passed'] for row in rows)} 组；累计 {audit['total_accepted_matches']} 次有效配准，拒绝 {audit['total_rejected_matches']} 次，跟踪丢失 {audit['total_tracking_losses']} 次。", '',
             '每次 FAST-LIO 重启建立独立的 `camera_init`。下面的起点用首次确认的地图变换回算到首个前端位姿；每组的平移和姿态均从点云估计，没有强制使用相同起点或航向。首个前端位姿略晚于录包起点，这些差异也包含实际摆放、初始化与测量误差。', '',
             '| Session | 起点 x/y/z (m) | R/P/Y (°) | 点面残差中位数 (mm) | 定位位姿 | 通过 |',
             '| --- | --- | --- | ---: | ---: | --- |']
    for row in rows:
        position = '/'.join(f'{v:.4f}' for v in row['first_usable_pose_in_map']['position_m'])
        attitude = '/'.join(f'{v:+.3f}' for v in row['first_usable_pose_in_map']['rpy_deg'])
        lines.append(f"| `{row['session']}` | {position} | {attitude} | {row['plane_rmse_m']['median'] * 1000:.1f} | {row['localized_poses']} | {'是' if row['passed'] else '否'} |")
    lines += ['', f"估计起点距用户锚点最远 {audit['max_start_distance_m'] * 100:.2f} cm。表中残差是点云与地图的拟合程度，不能当作绝对定位误差。", '',
              '统一后的结果在各 session 的 `localization/trajectory.tum`；原始 `trajectory.tum` 仍属于各自的 `camera_init`。`audit.json` 保存每组首次与最终 `map -> camera_init` 的 4×4 变换。后端持续更新变换以校正前端漂移，因此不能只用一个初始变换替代整个定位结果。', '',
              '![固定地图与全部轨迹](coordinate_consistency.png)', '',
              '## 与 VLP 的独立检查', '',
              '使用已有 `vlp_position_rss_1hz.txt` 的原始 ENU x/y/z，不交换 x/y；只在导出 INS 配置 `initpos` 时才使用 NEU。导出时间已经修正到 FFT 中点，不再减 0.5 s。比较位置为地图中的 IMU 位置加姿态旋转后的 IMU→PD 杆臂 `[0.032, 0.100, -0.005]` m。跨越超过 0.3 s 的轨迹间隔不插值。', '',
              'VLP 不参与定位，也不作为真值。直接 RMSE 不做平移/旋转拟合；中心化航向拟合仅检查轨迹的整体轴向关系，水平运动不足时不报告航向。', '',
              '| Session | 样本 | 直接三维 RMSE (m) | 中心化航向差 (°) | XY 相关性 | 拟合航向/平移后 RMSE (m) |',
              '| --- | ---: | ---: | ---: | ---: | ---: |']
    for row in rows:
        vlp = row['vlp']
        if not vlp.get('sufficient_samples'):
            lines.append(f"| `{row['session']}` | {vlp.get('samples', 0)} | 无足够数据 | — | — | — |")
            continue
        yaw = f"{vlp['centered_heading_fit_deg']:+.2f}" if vlp['sufficient_motion_for_heading_check'] else '运动不足'
        correlation = f"{vlp['centered_xy_correlation']:.3f}" if vlp['sufficient_motion_for_heading_check'] else '—'
        fitted = f"{vlp['diagnostic_rmse_after_yaw_translation_fit_m']:.3f}" if vlp['sufficient_motion_for_heading_check'] else '—'
        lines.append(f"| `{row['session']}` | {vlp['samples']} | {vlp['direct_3d_rmse_m']:.3f} | {yaw} | {correlation} | {fitted} |")
    outliers = [row for row in rows if (row['vlp'].get('diagnostic_rmse_after_yaw_translation_fit_m') or 0) > .5]
    if outliers:
        names = '、'.join('`' + row['session'] + '`' for row in outliers)
        lines += ['', f'{names} 与 VLP 的差异突出；即使拟合一个整体航向和平移，残差仍超过 0.5 m，不能用单个坐标变换解释。这不构成雷达坐标系不一致的证据，仍需结合 VLP 的动态测量误差和时间同步进一步排查。']
    if (output / 'vlp_comparison.png').exists():
        lines += ['', '![VLP 与地图定位独立对比](vlp_comparison.png)']
    lines += ['', '## 验证范围', '',
              '- 所有 session 均使用同一张只读地图与相同外参；构建源 bag SHA-256 与 metadata 一致，PCD 与 NPZ 点数据完全一致。地图文件校验值保存在 `audit.json`。',
              '- `20261006_141659_mt57dgle` 使用已审计的回放调度修正副本。消息内容、Header 时间和原始 1.4 s 缺口保留，只修正最初一批消息的播放调度；原始 bag 未改动。',
              '- 用户的 RPY=0 定义地图轴向；地图的重力方向保存在 metadata，不能仅凭此锚点证明地图严格等同于测量级 ENU。',
              '- 这张地图来自起始静置扫描，没有实施运动轨迹回环或位姿图优化。已验证当前单房间几何的自动定位与持续匹配，未验证其他区域或长期环境变化。',
              '- 配准耗时来自当前工作机的离线回放，不能直接作为 Jetson 硬件实时性能或绝对精度结论。', '']
    rejected = [(row['session'], row['counts']['rejected_matches']) for row in rows if row['counts']['rejected_matches']]
    if rejected:
        lines += ['候选拒绝记录：' + '，'.join(f'`{name}` {count} 次' for name, count in rejected) + '。拒绝是质量门限的正常行为；跟踪丢失次数另行统计。', '']
    (output / 'report.md').write_text('\n'.join(lines))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path, default=WS / 'log/fixed_maps/130152_start')
    parser.add_argument('--results', nargs='+', type=Path, default=[WS / 'log/fixed_map_validation' / name
                       for name in ('anchor_session', 'other_session', 'all_sessions')])
    parser.add_argument('--output', type=Path, default=WS / 'log/fixed_map_validation/coordinate_audit')
    parser.add_argument('--expected-sessions', type=int, default=13)
    args = parser.parse_args()
    metadata = json.loads((args.map / 'metadata.json').read_text())
    with np.load(args.map / 'map.npz', allow_pickle=False) as data:
        points = data['points'].copy()
    pcd = (args.map / 'map.pcd').read_bytes().split(b'DATA binary\n', 1)[1]
    if not np.array_equal(np.frombuffer(pcd, dtype='<f4').reshape(-1, 4), points):
        raise ValueError('PCD/NPZ map data differs')
    source_hashes = {name: sha256(Path(metadata['source_bag']) / name) for name in metadata['source_bag_sha256']}
    if source_hashes != metadata['source_bag_sha256']:
        raise ValueError('Source bag no longer matches map metadata')
    paths = {}
    for root in args.results:
        for path in root.rglob('localization/summary.json'):
            session = path.parent.parent.name
            if session in paths and paths[session].resolve() != path.resolve():
                raise ValueError(f'Duplicate result for {session}; provide specific --results roots')
            paths[session] = path
    if len(paths) != args.expected_sessions:
        raise ValueError(f'Expected {args.expected_sessions} sessions, found {len(paths)}')
    rows, trajectories = [], []
    for session, path in sorted(paths.items()):
        row, trajectory = audit_session(path, metadata)
        rows.append(row); trajectories.append(trajectory)
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    audit = dict(map_directory=str(args.map.resolve()), map_points=len(points),
                 map_sha256={name: sha256(args.map / name) for name in ('map.pcd', 'map.npz', 'metadata.json')},
                 source_bag_sha256_verified=source_hashes,
                 all_passed=all(row['passed'] for row in rows),
                 total_accepted_matches=sum(row['counts']['accepted_matches'] for row in rows),
                 total_rejected_matches=sum(row['counts']['rejected_matches'] for row in rows),
                 total_tracking_losses=sum(row['counts']['tracking_losses'] for row in rows),
                 max_start_distance_m=max(row['first_usable_pose_distance_from_anchor_m'] for row in rows),
                 sessions=rows)
    (output / 'audit.json').write_text(json.dumps(audit, indent=2, allow_nan=False) + '\n')
    with (output / 'starts.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['session', 'passed', 'x_m', 'y_m', 'z_m', 'roll_deg', 'pitch_deg', 'yaw_deg',
                         'plane_rmse_median_m', 'localized_poses'])
        for row in rows:
            pose = row['first_usable_pose_in_map']
            writer.writerow([row['session'], row['passed'], *pose['position_m'], *pose['rpy_deg'],
                             row['plane_rmse_m']['median'], row['localized_poses']])
    plot_results(output, points, rows, trajectories, metadata['anchor_position_m'])
    write_report(output, audit)
    print(json.dumps({key: audit[key] for key in ('all_passed', 'total_accepted_matches', 'total_rejected_matches',
                                                'total_tracking_losses', 'max_start_distance_m')}, indent=2))
    print(f'Audit: {output / "report.md"}')
    if not audit['all_passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
