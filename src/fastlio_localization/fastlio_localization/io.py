"""Read original ROS2 SQLite bags and fixed-map artifacts."""
import heapq
import json
from pathlib import Path
import sqlite3
import struct

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def cloud_message(points, header):
    """Serialize XYZI points without depending on workspace launcher scripts."""
    from sensor_msgs.msg import PointCloud2, PointField
    points = np.asarray(points, dtype='<f4').reshape(-1, 4)
    msg = PointCloud2(header=header, height=1, width=len(points), is_bigendian=False,
                     is_dense=True, point_step=16, row_step=16 * len(points))
    msg.fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
    msg.data = points.tobytes()
    return msg


def stamp_ns(data):
    endian = '<' if data[:2] == b'\x00\x01' else '>'
    sec, nsec = struct.unpack_from(endian + 'iI', data, 4)
    return sec * 10**9 + nsec


def messages(bag, topic):
    """Merge bag parts by recorded time, opening every input read-only."""
    paths = sorted(Path(bag).glob('*.db3'))
    if not paths:
        raise ValueError(f'No SQLite3 bag files: {bag}')
    connections = [sqlite3.connect(f'file:{p}?mode=ro', uri=True) for p in paths]
    try:
        cursors = [c.execute('SELECT m.timestamp,m.data FROM messages m JOIN topics t ON t.id=m.topic_id '
                             'WHERE t.name=? ORDER BY m.timestamp', (topic,)) for c in connections]
        yield from heapq.merge(*cursors, key=lambda item: item[0])
    finally:
        for c in connections:
            c.close()


def livox_cloud(data):
    """CDR1 CustomMsg, including per-point nanosecond acquisition offsets."""
    endian = '<' if data[:2] == b'\x00\x01' else '>'
    if data[:2] not in (b'\x00\x01', b'\x00\x00'):
        raise ValueError('Expected CDR1 CustomMsg')
    frame_length = struct.unpack_from(endian + 'I', data, 12)[0]
    offset = 16 + frame_length
    frame = data[16:offset - 1].decode()
    offset += (-(offset - 4)) % 8
    base, count = struct.unpack_from(endian + 'QI', data, offset)
    sequence = offset + 16
    if struct.unpack_from(endian + 'I', data, sequence)[0] != count or count == 0:
        raise ValueError('Invalid CustomMsg point count')
    dtype = np.dtype({'names': ['time', 'x', 'y', 'z', 'intensity', 'tag', 'line'],
                      'formats': [endian + 'u4'] + [endian + 'f4'] * 3 + ['u1'] * 3,
                      'offsets': [0, 4, 8, 12, 16, 17, 18], 'itemsize': 20})
    payload_offset = sequence + 4
    if len(data) < payload_offset + count * 20 - 1:
        raise ValueError('Truncated CustomMsg')
    raw = np.frombuffer(data + b'\0\0\0', dtype=dtype, count=count, offset=payload_offset)
    points = np.column_stack([raw[n] for n in ('x', 'y', 'z', 'intensity')]).astype(float)
    valid = np.isfinite(points).all(axis=1) & (raw['line'] < 4) & np.isin(raw['tag'] & 0x30, [0, 0x10])
    distances = np.linalg.norm(points[:, :3], axis=1)
    valid &= (distances > .5) & (distances <= 15.)
    return base, points[valid], raw['time'][valid].astype(np.int64), frame


def read_imu(bag):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    samples = []
    for _, data in messages(bag, '/imu/data'):
        msg = deserialize_message(data, Imu)
        samples.append((stamp_ns(data), msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z,
                        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z))
    result = np.asarray(samples, dtype=float)
    if len(result) < 20 or np.any(np.diff(result[:, 0]) <= 0) or not np.isfinite(result).all():
        raise ValueError('External IMU data missing, invalid or nonmonotonic')
    return result


class GyroDeskew:
    """Rotation-only deskew for a verified stationary map-building interval.

    Cross-scan registration handles small translation. Translational deskew is
    intentionally not fabricated from startup accelerometer integration.
    """
    def __init__(self, imu, start_ns, end_ns):
        static = imu[(imu[:, 0] >= start_ns) & (imu[:, 0] <= end_ns)]
        if len(static) < 50:
            raise ValueError('Insufficient IMU coverage in map-building interval')
        self.bias = static[:, 1:4].mean(axis=0)
        self.up = static[:, 4:7].mean(axis=0)
        self.up /= np.linalg.norm(self.up)
        self.gyro_p95 = float(np.quantile(np.linalg.norm(static[:, 1:4] - self.bias, axis=1), .95))
        self.acc_std = np.std(static[:, 4:7], axis=0)
        if self.gyro_p95 > .05 or np.max(self.acc_std) > .25:
            raise ValueError('Initial interval is moving; select a stationary segment')
        selected = imu[(imu[:, 0] >= start_ns - 20_000_000) & (imu[:, 0] <= end_ns + 20_000_000)]
        self.times = (selected[:, 0] - start_ns) / 1e9
        if self.times[0] > 0 or self.times[-1] < (end_ns - start_ns) / 1e9 or np.max(np.diff(self.times)) > .025:
            raise ValueError('IMU coverage/gaps do not permit reliable rotational deskew')
        rotations = [np.eye(3)]
        for i, dt in enumerate(np.diff(self.times)):
            omega = .5 * (selected[i, 1:4] + selected[i + 1, 1:4]) - self.bias
            rotations.append(rotations[-1] @ Rotation.from_rotvec(omega * dt).as_matrix())
        self.slerp = Slerp(self.times, Rotation.from_matrix(rotations))
        self.reference = self.slerp(0).inv()
        self.start_ns = start_ns

    def to_reference(self, points, point_stamps_ns):
        times = (point_stamps_ns - self.start_ns) / 1e9
        return (self.reference * self.slerp(times)).apply(points)


def write_pcd(path, points):
    points = np.asarray(points, dtype='<f4').reshape(-1, 4)
    if not len(points) or not np.isfinite(points).all():
        raise ValueError('Cannot save an empty/invalid map')
    header = ('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n'
              'TYPE F F F F\nCOUNT 1 1 1 1\n' + f'WIDTH {len(points)}\nHEIGHT 1\n'
              f'VIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA binary\n')
    with Path(path).open('wb') as stream:
        stream.write(header.encode()); stream.write(points.tobytes())


def load_map(directory, params=None):
    from .geometry import FixedMap
    directory = Path(directory)
    meta = json.loads((directory / 'metadata.json').read_text())
    if meta.get('schema_version') != 1 or meta.get('body_frame') != 'body':
        raise ValueError('Unsupported fixed-map artifact')
    with np.load(directory / 'map.npz', allow_pickle=False) as arrays:
        map_ = FixedMap(arrays['points'], arrays['atlas_positions'], arrays['atlas_descriptors'],
                        arrays['level_rotation'], params)
    return map_, meta
