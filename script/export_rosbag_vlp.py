#!/usr/bin/env python3
"""Export 1 Hz VLP data and an OB_GINS_VLP configuration for fusion experiments.

Only the Python standard library is required. Configuration generation preserves
the template text except for six top-level fields.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
import re
import sqlite3
import sys
import tempfile
from contextlib import closing
from dataclasses import dataclass
from decimal import Decimal, InvalidOperation
from pathlib import Path
from typing import Iterator, Sequence, TypeVar

from export_rosbag_imu import CdrError, CdrReader


NANOSECONDS_PER_SECOND = 1_000_000_000
POSITION_TOPIC = "/vlp/position"
POSITION_TYPE = "geometry_msgs/msg/PointStamped"
RSS_TOPIC = "/vlp/rss"
RSS_TYPE = "std_msgs/msg/Float64MultiArray"
FIXED_ERRORS = (0.5, 2, 0.5, 0.5, 0.5, 0.5)
DEFAULT_CONFIG_TEMPLATE = Path(__file__).resolve().parents[1] / "config/ob_gins_vlp_template.yaml"


@dataclass(frozen=True)
class TimedVector:
    bag_ns: int
    values: tuple[float, ...]


@dataclass(frozen=True)
class FusionConfig:
    text: str
    starttime: int
    endtime: int
    result_dir: Path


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


def read_imu_time_range(path: Path) -> tuple[Decimal, Decimal]:
    """Read actual exported timestamps without rounding Unix times to floats."""
    first = previous = None
    with path.open(encoding="ascii") as stream:
        for line_number, line in enumerate(stream, 1):
            fields = line.split()
            if not fields:
                continue
            if len(fields) != 7:
                raise ValueError(f"{path}:{line_number}: expected 7 IMU columns")
            try:
                timestamp = Decimal(fields[0])
            except InvalidOperation as error:
                raise ValueError(f"{path}:{line_number}: invalid IMU timestamp") from error
            if not timestamp.is_finite():
                raise ValueError(f"{path}:{line_number}: non-finite IMU timestamp")
            if previous is not None and timestamp < previous:
                raise ValueError(f"{path}:{line_number}: IMU timestamps go backwards")
            if first is None:
                first = timestamp
            previous = timestamp
    if first is None or previous is None:
        raise ValueError(f"IMU file contains no samples: {path}")
    return first, previous


def split_yaml_comment(value: str) -> tuple[str, str]:
    """Find an inline comment while respecting quoted path strings."""
    quote = None
    index = 0
    while index < len(value):
        char = value[index]
        if quote == '"' and char == "\\":
            index += 2
            continue
        if quote == "'" and value[index:index + 2] == "''":
            index += 2
            continue
        if quote is not None:
            if char == quote:
                quote = None
        elif index == 0 and char in ("'", '"'):
            quote = char
        elif char == "#" and (index == 0 or value[index - 1].isspace()):
            return value[:index], value[index:]
        index += 1
    return value, ""


def replace_config_fields(template: str, replacements: dict[str, str]) -> str:
    """Replace only single-line top-level values; retain all other text."""
    counts = dict.fromkeys(replacements, 0)
    lines = []
    for line in template.splitlines(keepends=True):
        content = line.rstrip("\r\n")
        newline = line[len(content):]
        match = re.match(r"^([A-Za-z_][A-Za-z0-9_]*):([ \t]*)(.*)$", content)
        if match is not None and match[1] in replacements:
            key, spacing, payload = match.groups()
            old_value, comment = split_yaml_comment(payload)
            stripped = old_value.strip()
            if (not stripped or stripped.startswith(("|", ">"))
                    or (stripped.startswith("[") and not stripped.endswith("]"))):
                raise ValueError(f"template field {key!r} must have a single-line value")
            trailing = old_value[len(old_value.rstrip(" \t")):]
            content = f"{key}:{spacing or ' '}{replacements[key]}{trailing}{comment}"
            counts[key] += 1
        lines.append(content + newline)
    invalid = [key for key, count in counts.items() if count != 1]
    if invalid:
        raise ValueError("template must contain each field exactly once: " + ", ".join(invalid))
    return "".join(lines)


def prepare_fusion_config(
    rows: Sequence[tuple[int, TimedVector, TimedVector]],
    imu_file: Path,
    vlp_file: Path,
    template_file: Path,
    precision: int,
) -> FusionConfig:
    imu_start, imu_end = read_imu_time_range(imu_file)
    common_rows = [row for row in rows if imu_start <= Decimal(row[0]) <= imu_end]
    if len(common_rows) < 2:
        raise ValueError(
            "VLP and IMU must share at least two exported VLP epochs; "
            "use IMU absolute timestamps on the same clock as VLP"
        )
    starttime, position, _ = common_rows[0]
    endtime = common_rows[-1][0]
    # The real-time solution uses the LED's ENU coordinates. The YAML expects
    # NEU: OB_GINS_VLP negates Z itself and applies the PD-to-IMU lever arm.
    x, y, z = position.values
    result_dir = vlp_file.resolve().parent / "ob_gins_output"
    replacements = {
        "imufile": json.dumps(str(imu_file.resolve()), ensure_ascii=False),
        "vlpfile": json.dumps(str(vlp_file.resolve()), ensure_ascii=False),
        "outputpath": json.dumps(str(result_dir), ensure_ascii=False),
        "starttime": str(starttime),
        "endtime": str(endtime),
        "initpos": f"[{y:.{precision}f}, {x:.{precision}f}, {z:.{precision}f}]",
    }
    with template_file.open(encoding="utf-8", newline="") as stream:
        config_text = replace_config_fields(stream.read(), replacements)
    return FusionConfig(config_text, starttime, endtime, result_dir)


def write_config(path: Path, text: str) -> None:
    """Publish a complete YAML file without leaving a partially written file."""
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", newline="", dir=path.parent,
            prefix=f".{path.name}.", suffix=".tmp", delete=False,
        ) as stream:
            temporary = Path(stream.name)
            stream.write(text)
        temporary.replace(path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "VLP-LiDAR-DART: export /vlp/position and /vlp/rss at integer FFT-window midpoint "
            "seconds (estimated from bag timestamps). Output: time, x, y, z, "
            "six recorded RSS values, six fixed error values. Also generate an "
            "OB_GINS_VLP YAML using an existing IMU export unless --no-config is set."
        )
    )
    parser.add_argument("bag", type=Path, help="path to rosbag_*.db3")
    parser.add_argument("output", type=Path, help="output text file")
    parser.add_argument(
        "--imu-file", type=Path,
        help="existing IMU export (default: imu_body.txt beside the VLP output)",
    )
    parser.add_argument(
        "--config-template", type=Path, default=DEFAULT_CONFIG_TEMPLATE,
        help="OB_GINS_VLP template (default: %(default)s)",
    )
    parser.add_argument(
        "--config-output", type=Path,
        help="output YAML (default: ob_gins_vlp.yaml beside the VLP output)",
    )
    parser.add_argument(
        "--no-config", action="store_true", help="export only VLP, without generating YAML",
    )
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
    args.bag = args.bag.expanduser()
    args.output = args.output.expanduser()
    args.imu_file = (args.imu_file or args.output.parent / "imu_body.txt").expanduser()
    args.config_template = args.config_template.expanduser()
    args.config_output = (args.config_output or args.output.parent / "ob_gins_vlp.yaml").expanduser()
    if not args.bag.is_file():
        parser.error(f"bag database does not exist: {args.bag}")
    if args.output.resolve() == args.bag.resolve():
        parser.error("output must not overwrite the rosbag database")
    if not args.no_config:
        inputs = {args.bag.resolve(), args.imu_file.resolve(), args.config_template.resolve()}
        if args.output.resolve() in inputs or args.config_output.resolve() in inputs:
            parser.error("VLP and YAML outputs must not overwrite the bag, IMU file or template")
        if args.output.resolve() == args.config_output.resolve():
            parser.error("VLP and YAML outputs must be different files")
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
        for _, position, rss in rows:
            if len(position.values) != 3:
                raise ValueError("position message does not contain exactly 3 values")
            if len(rss.values) != 6:
                raise ValueError(f"RSS message contains {len(rss.values)} values, expected 6")

        # Validate dependencies and render before replacing either output. A
        # missing IMU, invalid template or insufficient overlap keeps old exports.
        config = None
        if not args.no_config:
            config = prepare_fusion_config(
                rows, args.imu_file, args.output, args.config_template, args.precision,
            )
            args.config_output.parent.mkdir(parents=True, exist_ok=True)
            config.result_dir.mkdir(parents=True, exist_ok=True)

        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("w", encoding="ascii", newline="\n") as stream:
            for second, position, rss in rows:
                # RSS is already scaled by the real-time node.
                measured = position.values + rss.values
                fields = [f"{second}.00"]
                fields.extend(f"{value:.{args.precision}f}" for value in measured)
                fields.extend(str(value) for value in FIXED_ERRORS)
                stream.write("\t".join(fields) + "\n")
        if config is not None:
            write_config(args.config_output, config.text)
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
        f"maximum corrected integer-second offset={maximum_offset_ns / 1e6:.3f} ms)",
        file=sys.stderr,
    )
    if config is not None:
        print(
            f"generated OB_GINS_VLP config at {args.config_output} "
            f"(common VLP/IMU epochs: {config.starttime} through {config.endtime}, "
            "initpos=ENU to NEU at the first common epoch)",
            file=sys.stderr,
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
