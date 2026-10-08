"""Scan Context proposals and geometrically verified fixed-map registration.

Architecture and descriptor design reference gisbi-kim/FAST_LIO_SLAM.
This is an independent NumPy/SciPy implementation, with no upstream code copied.
"""
from dataclasses import dataclass
import time

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def transform(points, pose):
    return np.asarray(points) @ pose[:3, :3].T + pose[:3, 3]


def inverse(pose):
    result = np.eye(4)
    result[:3, :3] = pose[:3, :3].T
    result[:3, 3] = -result[:3, :3] @ pose[:3, 3]
    return result


def pose_delta(a, b):
    relative = inverse(a) @ b
    return float(np.linalg.norm(relative[:3, 3])), float(Rotation.from_matrix(relative[:3, :3]).magnitude())


def align_directions(source, destination):
    """Shortest rotation between up vectors; yaw remains for Scan Context."""
    source, destination = np.asarray(source, dtype=float), np.asarray(destination, dtype=float)
    if not np.isfinite([source, destination]).all() or min(np.linalg.norm(source), np.linalg.norm(destination)) < 1e-6:
        raise ValueError('Invalid gravity direction')
    source, destination = source / np.linalg.norm(source), destination / np.linalg.norm(destination)
    axis = np.cross(source, destination)
    sine, cosine = np.linalg.norm(axis), np.clip(source @ destination, -1., 1.)
    if sine < 1e-9:
        if cosine > 0:
            return np.eye(3)
        axis = np.cross(source, np.eye(3)[np.argmin(np.abs(source))])
        axis /= np.linalg.norm(axis)
        return Rotation.from_rotvec(axis * np.pi).as_matrix()
    return Rotation.from_rotvec(axis / sine * np.arctan2(sine, cosine)).as_matrix()


def voxelize(points, size):
    points = np.asarray(points)
    if size <= 0 or not np.isfinite(size):
        raise ValueError('Voxel size must be positive and finite')
    if not len(points):
        return points.copy()
    keys = np.floor(points[:, :3] / size).astype(np.int64)
    _, groups, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    result = np.zeros((len(counts), points.shape[1]), dtype=np.float64)
    np.add.at(result, groups, points)
    return result / counts[:, None]


def normals(points, neighbors=20):
    tree = cKDTree(points)
    _, indices = tree.query(points, k=min(neighbors, len(points)), workers=1)
    patches = points[indices]
    centered = patches - patches.mean(axis=1, keepdims=True)
    values, vectors = np.linalg.eigh(np.einsum('nki,nkj->nij', centered, centered))
    return vectors[:, :, 0], values[:, 0] / np.maximum(values.sum(axis=1), 1e-12)


def descriptor(points, radius=15., rings=20, sectors=60):
    """Polar bins storing maximum height, as in the Scan Context paper."""
    points = np.asarray(points)
    distances = np.linalg.norm(points[:, :2], axis=1)
    valid = np.isfinite(points).all(axis=1) & (distances < radius) & (distances > .1)
    points, distances = points[valid], distances[valid]
    r = np.minimum((distances / radius * rings).astype(int), rings - 1)
    s = ((np.arctan2(points[:, 1], points[:, 0]) % (2 * np.pi)) / (2 * np.pi) * sectors).astype(int) % sectors
    result = np.full((rings, sectors), -np.inf)
    np.maximum.at(result, (r, s), points[:, 2] + 3.)
    result[~np.isfinite(result)] = 0
    return result


def yaw_proposals(reference, query, count=2):
    scores = []
    for shift in range(query.shape[1]):
        shifted = np.roll(query, shift, axis=1)
        lengths = np.linalg.norm(reference, axis=0) * np.linalg.norm(shifted, axis=0)
        valid = lengths > 1e-9
        score = 1 - np.mean(np.sum(reference[:, valid] * shifted[:, valid], axis=0) / lengths[valid]) if valid.any() else 1.
        scores.append(float(score))
    proposals = []
    for shift in np.argsort(scores):
        angle = shift * 2 * np.pi / query.shape[1]
        if all(abs(np.arctan2(np.sin(angle - a), np.cos(angle - a))) > np.pi / 3 for _, a in proposals):
            proposals.append((scores[shift], angle))
        if len(proposals) == count:
            break
    return proposals


@dataclass
class Match:
    pose: np.ndarray
    overlap: float
    rmse: float
    plane_rmse: float
    condition: float
    elapsed_s: float = 0.
    ambiguity_ratio: float = 0.

    @property
    def score(self):
        return self.rmse + .2 * (1 - self.overlap)

    def metrics(self):
        return dict(overlap=self.overlap, rmse_m=self.rmse if np.isfinite(self.rmse) else None,
                    plane_rmse_m=self.plane_rmse if np.isfinite(self.plane_rmse) else None,
                    geometry_condition=self.condition, elapsed_s=self.elapsed_s,
                    ambiguity_ratio=self.ambiguity_ratio)


class Target:
    def __init__(self, points, size):
        self.points = voxelize(points[:, :3], size)
        if len(self.points) < 30:
            raise ValueError('Not enough target points')
        self.tree = cKDTree(self.points)
        self.normals, self.curvature = normals(self.points)
        self.size = size

    def fit(self, source, guess, iterations=25, max_distance=.5, point_to_plane=True):
        pose = np.array(guess, dtype=float, copy=True)
        condition = 0.
        for _ in range(iterations):
            world = transform(source, pose)
            distances, indices = self.tree.query(world, workers=1)
            valid = distances < max_distance
            if valid.sum() < 30:
                break
            # Trim distant associations while keeping spatially distributed constraints.
            valid &= distances <= np.quantile(distances[valid], .9)
            p, q = world[valid], self.points[indices[valid]]
            if point_to_plane:
                n = self.normals[indices[valid]]
                planar = self.curvature[indices[valid]] < .08
                p, q, n = p[planar], q[planar], n[planar]
                if len(p) < 30:
                    break
                residual = np.einsum('ij,ij->i', p - q, n)
                # Rotations about the transformed sensor origin avoid dependence on map origin.
                center = pose[:3, 3]
                jacobian = np.column_stack((np.cross(p - center, n), n))
                weights = np.minimum(1., .05 / np.maximum(np.abs(residual), 1e-12))
                scaled = jacobian * np.sqrt(weights[:, None])
                hessian = scaled.T @ scaled
                eigenvalues = np.linalg.eigvalsh(hessian)
                condition = float(eigenvalues[0] / max(eigenvalues[-1], 1e-12))
                step = np.linalg.lstsq(scaled, -residual * np.sqrt(weights), rcond=1e-5)[0]
                if np.linalg.norm(step[:3]) > .25:
                    step *= .25 / np.linalg.norm(step[:3])
                if np.linalg.norm(step[3:]) > .5:
                    step *= .5 / np.linalg.norm(step[3:])
                pose[:3, :3] = Rotation.from_rotvec(step[:3]).as_matrix() @ pose[:3, :3]
                pose[:3, 3] += step[3:]
                if np.linalg.norm(step[:3]) < 1e-4 and np.linalg.norm(step[3:]) < 2e-4:
                    break
            else:
                pc, qc = p.mean(axis=0), q.mean(axis=0)
                u, _, vt = np.linalg.svd((p - pc).T @ (q - qc))
                rotation = vt.T @ np.diag([1., 1., np.linalg.det(vt.T @ u.T)]) @ u.T
                delta = np.eye(4); delta[:3, :3] = rotation; delta[:3, 3] = qc - rotation @ pc
                pose = delta @ pose
                if np.linalg.norm(delta[:3, 3]) < 1e-4 and Rotation.from_matrix(rotation).magnitude() < 1e-4:
                    break
        world = transform(source, pose)
        distances, indices = self.tree.query(world, workers=1)
        valid = distances < .20
        overlap = float(valid.mean())
        if valid.sum() < 30:
            return Match(pose, overlap, float('inf'), float('inf'), condition)
        inliers = distances[valid]
        trimmed = inliers <= np.quantile(inliers, .9)
        rmse = float(np.sqrt(np.mean(inliers[trimmed] ** 2)))
        errors = np.einsum('ij,ij->i', world[valid] - self.points[indices[valid]], self.normals[indices[valid]])
        return Match(pose, overlap, rmse, float(np.sqrt(np.mean(errors ** 2))), condition)


class FixedMap:
    def __init__(self, points, atlas_positions, atlas_descriptors, level_rotation, params=None):
        self.params = dict(min_overlap=.65, max_rmse_m=.10, max_plane_rmse_m=.06,
                           min_geometry_condition=1e-4, max_ambiguity_ratio=.92)
        self.params.update(params or {})
        self.points = points.copy()
        self.points.flags.writeable = False
        self.coarse = Target(points, .35)
        self.fine = Target(points, .10)
        self.positions = atlas_positions
        self.descriptors = atlas_descriptors
        self.level_rotation = level_rotation
        self.keys = self.descriptors.mean(axis=2)

    def accepted(self, result):
        return (result.overlap >= self.params['min_overlap'] and result.rmse <= self.params['max_rmse_m']
                and result.plane_rmse <= self.params['max_plane_rmse_m']
                and result.condition >= self.params['min_geometry_condition']
                and result.ambiguity_ratio <= self.params['max_ambiguity_ratio'])

    def track(self, points, guess):
        start = time.monotonic()
        source = voxelize(points[:, :3], .15)
        result = self.fine.fit(source, guess, max_distance=.4)
        result.elapsed_s = time.monotonic() - start
        return result

    def global_match(self, points, up_body=None):
        start = time.monotonic()
        up_body = np.array([0., 0., 1.]) if up_body is None else np.asarray(up_body)
        level_body = align_directions(up_body, [0., 0., 1.])
        leveled = points[:, :3] @ level_body.T
        query = descriptor(leveled)
        key = query.mean(axis=1)
        nearest = np.argsort(np.linalg.norm(self.keys - key, axis=1))[:6]
        proposals = []
        for index in nearest:
            for distance, yaw in yaw_proposals(self.descriptors[index], query):
                proposals.append((distance, index, yaw))
        coarse_source = voxelize(points[:, :3], .35)
        fits = []
        for _, index, yaw in sorted(proposals)[:12]:
            pose = np.eye(4)
            pose[:3, :3] = self.level_rotation @ Rotation.from_euler('z', yaw).as_matrix() @ level_body
            pose[:3, 3] = self.positions[index]
            result = self.coarse.fit(coarse_source, pose, iterations=30, max_distance=1.5, point_to_plane=False)
            fits.append(result)
        # Retain distinct hypotheses; fine registration supplies the geometric check.
        distinct = []
        source = voxelize(points[:, :3], .15)
        for fit in sorted(fits, key=lambda x: x.score):
            if any(pose_delta(fit.pose, other.pose)[0] < .3 and pose_delta(fit.pose, other.pose)[1] < .15 for other in distinct):
                continue
            distinct.append(self.fine.fit(source, fit.pose, max_distance=.6, iterations=35))
            if len(distinct) >= 5:
                break
        if not distinct:
            return Match(np.eye(4), 0., float('inf'), float('inf'), 0., time.monotonic() - start)
        distinct.sort(key=lambda x: x.score)
        best = distinct[0]
        competitors = [other for other in distinct[1:] if pose_delta(best.pose, other.pose)[0] > .5 or pose_delta(best.pose, other.pose)[1] > .3]
        if competitors:
            best.ambiguity_ratio = best.score / max(competitors[0].score, 1e-9)
        best.elapsed_s = time.monotonic() - start
        return best
