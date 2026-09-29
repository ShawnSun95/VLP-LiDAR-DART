#!/usr/bin/env python3
"""Export 1 Hz VLP data using estimated FFT-window midpoint times."""

from __future__ import annotations

import argparse
import bisect
import math
import sqlite3
import sys
from contextlib import closing
from dataclasses import dataclass
from pathlib import Path
from typing import Iterator, Sequence, TypeVar

from export_rosbag_imu import CdrError, CdrReader


NANOSECONDS_PER_SECOND = 1_000_000_000
POSITION_TOPIC = "/vlp/position"
POSITION_TYPE = "geometry_msgs/msg/PointStamped"
RSS_TOPIC = "/vlp/rss"
RSS_TYPE = "std_msgs/msg/Float64MultiArray"
FIXED_ERRORS = (0.5, 2, 0.5, 0.5, 0.5, 0.5)
RSS_DIVISOR = 1.27


@dataclass(frozen=True)
class TimedVector:
    bag_ns: int
    values: tuple[float, ...]


def decode_point_stamped(data: bytes, bag_ns: int) -> TimedVector:
    reader = CdrReader(data)
    reader.int32()   # header.stamp.sec; bag time is used for both VLP topics
    reader.uint32()  # header.stamp.nanosec
    reader.string()  # header.frame_id
    point = tuple(reader.float64() for _ in range(3))
    if not all(math.isfinite(value) for value in point):
        raise CdrError("PointStamped contains a non-finite position")
    return TimedVector(bag_ns=bag_ns, values=point)


def decode_float64_multi_array(data: bytes, bag_ns: int) -> TimedVector:
    reader = CdrReader(data)
    dimension_count = reader.uint32()
    for _ in range(dimension_count):
        reader.string()  # label
        reader.uint32()  # size
        reader.uint32()  # stride
    reader.uint32()  # layout.data_offset
    value_count = reader.uint32()
    values = tuple(reader.float64() for _ in range(value_count))
    if not all(math.isfinite(value) for value in values):
        raise CdrError("Float64MultiArray contains a non-finite value")
    return TimedVector(bag_ns=bag_ns, values=values)


def find_topic(
    connection: sqlite3.Connection, name: str, expected_type: str
) -> int:
    row = connection.execute(
        "SELECT id, type, serialization_format FROM topics WHERE name = ?", (name,)
    ).fetchone()
    if row is None:
        raise ValueError(f"topic {name!r} not found")
    topic_id, message_type, serialization = row
    if message_type != expected_type:
        raise ValueError(
            f"topic {name!r} has type {message_type!r}, expected {expected_type!r}"
        )
    if serialization != "cdr":
        raise ValueError(f"topic {name!r} uses unsupported format {serialization!r}")
    return int(topic_id)


def read_topic(
    connection: sqlite3.Connection,
    topic_id: int,
    decoder,
) -> list[TimedVector]:
    result = []
    rows = connection.execute(
        "SELECT timestamp, data FROM messages "
        "WHERE topic_id = ? ORDER BY timestamp, id",
        (topic_id,),
    )
    for timestamp, data in rows:
        result.append(decoder(data, int(timestamp)))
    return result


T = TypeVar("T", bound=TimedVector)


def nearest(records: Sequence[T], timestamps: Sequence[int], target_ns: int) -> T:
    index = bisect.bisect_left(timestamps, target_ns)
    candidates = []
    if index < len(records):
        candidates.append(records[index])
    if index > 0:
        candidates.append(records[index - 1])
    if not candidates:
        raise ValueError("cannot select from an empty topic")
    return min(candidates, key=lambda record: (abs(record.bag_ns - target_ns), record.bag_ns))


def synchronized_rows(
    positions: Sequence[TimedVector],
    rss_samples: Sequence[TimedVector],
    tolerance_ns: int,
    window_midpoint_offset_ns: int = 0,
) -> Iterator[tuple[int, TimedVector, TimedVector]]:
    """Select at corrected integer seconds while retaining original bag stamps.

    real_time_main publishes after collecting and processing the entire window.
    Both RSS and its derived position represent that window's midpoint, estimated
    as bag time minus half the window duration. Transport/processing delays are
    not recoverable from the headerless RSS messages and are not corrected here.
    """
    if tolerance_ns < 0 or window_midpoint_offset_ns < 0:
        raise ValueError("tolerance and window midpoint offset must be non-negative")
    if not positions or not rss_samples:
        raise ValueError("position and RSS topics must both contain messages")
    position_times = [record.bag_ns for record in positions]
    rss_times = [record.bag_ns for record in rss_samples]
    first_ns = max(position_times[0], rss_times[0]) - window_midpoint_offset_ns
    last_ns = min(position_times[-1], rss_times[-1]) - window_midpoint_offset_ns
    first_second = (first_ns + NANOSECONDS_PER_SECOND - 1) // NANOSECONDS_PER_SECOND
    last_second = last_ns // NANOSECONDS_PER_SECOND
    for second in range(first_second, last_second + 1):
        # To represent time t, select messages published near t + half a window.
        target_ns = second * NANOSECONDS_PER_SECOND + window_midpoint_offset_ns
        position = nearest(positions, position_times, target_ns)
        rss = nearest(rss_samples, rss_times, target_ns)
        position_error = abs(position.bag_ns - target_ns)
        rss_error = abs(rss.bag_ns - target_ns)
        if position_error > tolerance_ns or rss_error > tolerance_ns:
            continue
        yield second, position, rss


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Export /vlp/position and /vlp/rss at integer FFT-window midpoint "
            "seconds (estimated from bag timestamps). Output: time, x, y, z, "
            "six RSS values divided by 1.27, six fixed error values."
        )
    )
    parser.add_argument("bag", type=Path, help="path to rosbag_*.db3")
    parser.add_argument("output", type=Path, help="output text file")
    parser.add_argument(
        "--max-offset",
        type=float,
        default=0.2,
        help="maximum corrected-time distance from an integer second (seconds; default: %(default)s)",
    )
    parser.add_argument(
        "--fft-window-duration",
        type=float,
        default=1.0,
        help=(
            "FFT window duration used during recording, in seconds; subtract half "
            "from both topic timestamps before selection (default: %(default)s). "
            "Use 0 to disable time correction."
        ),
    )
    parser.add_argument(
        "--precision",
        type=int,
        default=6,
        help="decimal places for position and RSS values (default: %(default)s)",
    )
    args = parser.parse_args(argv)
    if not args.bag.is_file():
        parser.error(f"bag database does not exist: {args.bag}")
    if args.output.resolve() == args.bag.resolve():
        parser.error("output must not overwrite the rosbag database")
    if not math.isfinite(args.max_offset) or args.max_offset < 0:
        parser.error("--max-offset must be a finite non-negative number")
    if not math.isfinite(args.fft_window_duration) or args.fft_window_duration < 0:
        parser.error("--fft-window-duration must be a finite non-negative number")
    if not 0 <= args.precision <= 15:
        parser.error("--precision must be between 0 and 15")
    return args


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    uri = args.bag.resolve().as_uri() + "?mode=ro"
    try:
        with closing(sqlite3.connect(uri, uri=True)) as connection:
            position_id = find_topic(connection, POSITION_TOPIC, POSITION_TYPE)
            rss_id = find_topic(connection, RSS_TOPIC, RSS_TYPE)
            positions = read_topic(connection, position_id, decode_point_stamped)
            rss_samples = read_topic(connection, rss_id, decode_float64_multi_array)

        tolerance_ns = round(args.max_offset * NANOSECONDS_PER_SECOND)
        midpoint_offset_ns = round(args.fft_window_duration * NANOSECONDS_PER_SECOND / 2)
        rows = list(synchronized_rows(positions, rss_samples, tolerance_ns, midpoint_offset_ns))
        if not rows:
            raise ValueError("no synchronized integer-second samples were found")

        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("w", encoding="ascii", newline="\n") as stream:
            for second, position, rss in rows:
                if len(position.values) != 3:
                    raise ValueError("position message does not contain exactly 3 values")
                if len(rss.values) != 6:
                    raise ValueError(
                        f"RSS message contains {len(rss.values)} values, expected 6"
                    )
                # Scale only RSS; recorded positions are selected, not re-solved.
                measured = position.values + tuple(value / RSS_DIVISOR for value in rss.values)
                fields = [f"{second}.00"]
                fields.extend(f"{value:.{args.precision}f}" for value in measured)
                fields.extend(str(value) for value in FIXED_ERRORS)
                stream.write("\t".join(fields) + "\n")
    except (CdrError, OSError, sqlite3.Error, ValueError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1

    maximum_offset_ns = max(
        max(
            abs(position.bag_ns - midpoint_offset_ns - second * NANOSECONDS_PER_SECOND),
            abs(rss.bag_ns - midpoint_offset_ns - second * NANOSECONDS_PER_SECOND),
        )
        for second, position, rss in rows
    )
    print(
        f"exported {len(rows)} synchronized 1 Hz rows to {args.output} "
        f"({rows[0][0]}.00 through {rows[-1][0]}.00, "
        f"window midpoint correction=-{midpoint_offset_ns / 1e9:g} s, "
        f"RSS divisor={RSS_DIVISOR:g}, "
        f"maximum corrected integer-second offset={maximum_offset_ns / 1e6:.3f} ms)",
        file=sys.stderr,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
