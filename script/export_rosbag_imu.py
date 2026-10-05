#!/usr/bin/env python3
"""Export IMU data from a ROS 2 sqlite3 bag for VLP/INS experiments.

The output has no header and contains seven tab-separated columns:
time[s], wx, wy, wz [rad/s], ax, ay, az [m/s^2].
Vectors remain in the stored body frame unless --output-frame enu is requested.

This implementation only uses the Python standard library, so it can also run
on a machine where ROS 2 is not installed.
"""

from __future__ import annotations

import argparse
import math
import sqlite3
import struct
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import BinaryIO, Iterable, Iterator, Sequence


IMU_TYPE = "sensor_msgs/msg/Imu"


class CdrError(ValueError):
    """Raised when a serialized CDR message is malformed or unsupported."""


class CdrReader:
    """Small CDR1 reader for the fixed sensor_msgs/msg/Imu layout."""

    def __init__(self, data: bytes):
        if len(data) < 4:
            raise CdrError("CDR message is shorter than its 4-byte encapsulation")
        representation = int.from_bytes(data[:2], "big")
        if representation not in (0, 1):
            raise CdrError(
                f"unsupported CDR representation 0x{representation:04x}; "
                "expected CDR_BE (0) or CDR_LE (1)"
            )
        self.data = data
        self.endian = "<" if representation == 1 else ">"
        self.base = 4
        self.pos = self.base

    def _align(self, size: int) -> None:
        relative = self.pos - self.base
        self.pos += (-relative) % size

    def _unpack(self, code: str, alignment: int):
        self._align(alignment)
        size = struct.calcsize(code)
        if self.pos + size > len(self.data):
            raise CdrError("unexpected end of CDR message")
        value = struct.unpack_from(self.endian + code, self.data, self.pos)[0]
        self.pos += size
        return value

    def int32(self) -> int:
        return int(self._unpack("i", 4))

    def uint32(self) -> int:
        return int(self._unpack("I", 4))

    def float64(self) -> float:
        return float(self._unpack("d", 8))

    def string(self) -> str:
        length = self.uint32()
        if length == 0 or self.pos + length > len(self.data):
            raise CdrError("invalid CDR string length")
        raw = self.data[self.pos : self.pos + length]
        self.pos += length
        if raw[-1] != 0:
            raise CdrError("CDR string is not NUL-terminated")
        return raw[:-1].decode("utf-8")

    def skip_float64(self, count: int) -> None:
        self._align(8)
        byte_count = 8 * count
        if self.pos + byte_count > len(self.data):
            raise CdrError("unexpected end of CDR message")
        self.pos += byte_count


@dataclass(frozen=True)
class ImuRecord:
    header_ns: int
    bag_ns: int
    frame_id: str
    orientation: tuple[float, float, float, float]
    orientation_available: bool
    angular_velocity: tuple[float, float, float]
    linear_acceleration: tuple[float, float, float]


def decode_imu_cdr(data: bytes, bag_ns: int) -> ImuRecord:
    """Decode the fields needed from one serialized sensor_msgs/msg/Imu."""
    reader = CdrReader(data)
    sec = reader.int32()
    nanosec = reader.uint32()
    if nanosec >= 1_000_000_000:
        raise CdrError(f"invalid header nanosecond value {nanosec}")
    frame_id = reader.string()

    orientation = tuple(reader.float64() for _ in range(4))
    orientation_covariance = tuple(reader.float64() for _ in range(9))
    gyro = tuple(reader.float64() for _ in range(3))
    reader.skip_float64(9)  # angular velocity covariance
    accel = tuple(reader.float64() for _ in range(3))
    reader.skip_float64(9)  # linear acceleration covariance

    values = orientation + gyro + accel
    if not all(math.isfinite(value) for value in values):
        raise CdrError("IMU message contains a non-finite gyro/acceleration value")
    return ImuRecord(
        header_ns=sec * 1_000_000_000 + nanosec,
        bag_ns=bag_ns,
        frame_id=frame_id,
        orientation=orientation,
        orientation_available=orientation_covariance[0] != -1.0,
        angular_velocity=gyro,
        linear_acceleration=accel,
    )


def to_enu(vector: Sequence[float], source: str) -> tuple[float, float, float]:
    """Express an ENU-, NED-, or NWU-resolved vector in ENU coordinates."""
    x, y, z = vector
    if source == "ENU":
        return x, y, z
    if source == "NED":
        return y, x, -z
    if source == "NWU":
        return -y, x, z
    raise ValueError(f"unsupported source coordinates {source!r}")


def rotate_by_quaternion(
    vector: Sequence[float], quaternion: Sequence[float]
) -> tuple[float, float, float]:
    """Rotate a vector using a ROS quaternion stored as (x, y, z, w)."""
    qx, qy, qz, qw = quaternion
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not math.isfinite(norm) or norm < 1e-12:
        raise CdrError("IMU orientation quaternion is invalid")
    qx, qy, qz, qw = (component / norm for component in (qx, qy, qz, qw))
    vx, vy, vz = vector
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + qy * tz - qz * ty,
        vy + qw * ty + qz * tx - qx * tz,
        vz + qw * tz + qx * ty - qy * tx,
    )


def find_topic(connection: sqlite3.Connection, topic_name: str) -> int:
    row = connection.execute(
        "SELECT id, type, serialization_format FROM topics WHERE name = ?",
        (topic_name,),
    ).fetchone()
    if row is None:
        available = ", ".join(
            name
            for (name,) in connection.execute(
                "SELECT name FROM topics ORDER BY name"
            ).fetchall()
        )
        raise ValueError(f"topic {topic_name!r} not found; available topics: {available}")
    topic_id, message_type, serialization = row
    if message_type != IMU_TYPE:
        raise ValueError(
            f"topic {topic_name!r} has type {message_type!r}, expected {IMU_TYPE!r}"
        )
    if serialization != "cdr":
        raise ValueError(
            f"topic {topic_name!r} uses {serialization!r}, expected 'cdr'"
        )
    return int(topic_id)


def iter_records(database: Path, topic_name: str) -> Iterator[ImuRecord]:
    uri = database.resolve().as_uri() + "?mode=ro"
    with sqlite3.connect(uri, uri=True) as connection:
        topic_id = find_topic(connection, topic_name)
        rows = connection.execute(
            "SELECT timestamp, data FROM messages "
            "WHERE topic_id = ? ORDER BY timestamp, id",
            (topic_id,),
        )
        for bag_ns, data in rows:
            yield decode_imu_cdr(data, int(bag_ns))


def format_nanoseconds(timestamp_ns: int, precision: int) -> str:
    """Format integer nanoseconds without losing epoch-time precision to float."""
    sign = "-" if timestamp_ns < 0 else ""
    absolute_ns = abs(timestamp_ns)
    if precision < 9:
        quantum = 10 ** (9 - precision)
        absolute_ns = (absolute_ns + quantum // 2) // quantum * quantum
    seconds, nanoseconds = divmod(absolute_ns, 1_000_000_000)
    if precision == 0:
        return f"{sign}{seconds}"
    fraction = f"{nanoseconds:09d}"
    if precision <= 9:
        fraction = fraction[:precision]
    else:
        fraction += "0" * (precision - 9)
    return f"{sign}{seconds}.{fraction}"


def write_records(
    records: Iterable[ImuRecord],
    stream: BinaryIO,
    *,
    time_source: str,
    relative: bool,
    output_frame: str,
    input_coordinates: str,
    precision: int,
) -> tuple[int, set[str]]:
    first_ns: int | None = None
    count = 0
    frames: set[str] = set()
    for record in records:
        timestamp_ns = record.header_ns if time_source == "header" else record.bag_ns
        if first_ns is None:
            first_ns = timestamp_ns
        output_ns = timestamp_ns - first_ns if relative else timestamp_ns
        if output_frame == "enu":
            if not record.orientation_available:
                raise CdrError(
                    "IMU orientation is marked unavailable; use --output-frame body"
                )
            gyro = to_enu(
                rotate_by_quaternion(record.angular_velocity, record.orientation),
                input_coordinates,
            )
            accel = to_enu(
                rotate_by_quaternion(record.linear_acceleration, record.orientation),
                input_coordinates,
            )
        else:
            gyro = record.angular_velocity
            accel = record.linear_acceleration
        vector_fields = gyro + accel
        line = (
            format_nanoseconds(output_ns, precision)
            + "\t"
            + "\t".join(f"{value:.{precision}f}" for value in vector_fields)
            + "\n"
        )
        stream.write(line.encode("ascii"))
        frames.add(record.frame_id)
        count += 1
    return count, frames


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "VLP-LiDAR-DART: export a ROS 2 sensor_msgs/msg/Imu topic to seven tab-separated "
            "columns: time, wx, wy, wz, ax, ay, az."
        )
    )
    parser.add_argument("bag", type=Path, help="path to rosbag_*.db3")
    parser.add_argument("output", type=Path, help="output text file")
    parser.add_argument("--topic", default="/imu/data", help="IMU topic (default: %(default)s)")
    parser.add_argument(
        "--time-source",
        choices=("header", "bag"),
        default="header",
        help="use message header or rosbag receive timestamps (default: %(default)s)",
    )
    parser.add_argument(
        "--relative-time",
        action="store_true",
        help="subtract the first timestamp; by default the ROS timestamp is retained",
    )
    parser.add_argument(
        "--output-frame",
        choices=("enu", "body"),
        default="body",
        help=(
            "rotate body-frame vectors into the navigation frame using the IMU "
            "quaternion with 'enu', or keep the stored body frame without any "
            "rotation with 'body' (default: %(default)s)"
        ),
    )
    parser.add_argument(
        "--input-coordinates",
        choices=("ENU", "NED", "NWU"),
        default="ENU",
        help=(
            "navigation-frame convention used by the stored orientation; the "
            "rotated vectors are converted to ENU; only used with --output-frame enu "
            "(default: %(default)s)"
        ),
    )
    parser.add_argument(
        "--precision",
        type=int,
        default=9,
        help="digits after the decimal point (default: %(default)s)",
    )
    args = parser.parse_args(argv)
    if not args.bag.is_file():
        parser.error(f"bag database does not exist: {args.bag}")
    if not 0 <= args.precision <= 15:
        parser.error("--precision must be between 0 and 15")
    if args.output.resolve() == args.bag.resolve():
        parser.error("output must not overwrite the rosbag database")
    return args


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    try:
        with args.output.open("wb") as stream:
            count, frames = write_records(
                iter_records(args.bag, args.topic),
                stream,
                time_source=args.time_source,
                relative=args.relative_time,
                output_frame=args.output_frame,
                input_coordinates=args.input_coordinates,
                precision=args.precision,
            )
        if count == 0:
            args.output.unlink(missing_ok=True)
            raise ValueError(f"topic {args.topic!r} contains no messages")
    except (CdrError, OSError, sqlite3.Error, ValueError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1

    print(
        f"exported {count} messages from {args.topic} to {args.output} "
        f"(source frame_id={','.join(sorted(frames)) or '<empty>'}, "
        f"output_frame={args.output_frame.upper()})",
        file=sys.stderr,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
