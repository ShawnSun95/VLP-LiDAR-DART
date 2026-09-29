import importlib.util
import contextlib
import io
import sqlite3
import struct
import sys
import tempfile
import unittest
from pathlib import Path


SCRIPT_DIR = Path(__file__).parents[1] / "script"
sys.path.insert(0, str(SCRIPT_DIR))
SCRIPT = SCRIPT_DIR / "export_rosbag_vlp.py"
SPEC = importlib.util.spec_from_file_location("export_rosbag_vlp", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)


class Writer:
    def __init__(self):
        self.data = bytearray(b"\x00\x01\x00\x00")
        self.base = 4

    def add(self, code, value, alignment):
        padding = -((len(self.data) - self.base) % alignment) % alignment
        self.data.extend(b"\x00" * padding)
        self.data.extend(struct.pack("<" + code, value))

    def string(self, value):
        encoded = value.encode() + b"\x00"
        self.add("I", len(encoded), 4)
        self.data.extend(encoded)


class ExportRosbagVlpTest(unittest.TestCase):
    def test_decode_point_stamped(self):
        writer = Writer()
        writer.add("i", 10, 4)
        writer.add("I", 20, 4)
        writer.string("map")
        for value in (1.25, 2.5, -3.75):
            writer.add("d", value, 8)
        record = MODULE.decode_point_stamped(bytes(writer.data), 123)
        self.assertEqual(record.bag_ns, 123)
        self.assertEqual(record.values, (1.25, 2.5, -3.75))

    def test_decode_rss(self):
        writer = Writer()
        writer.add("I", 1, 4)  # one layout dimension
        writer.string("led")
        writer.add("I", 6, 4)
        writer.add("I", 6, 4)
        writer.add("I", 0, 4)  # data_offset
        writer.add("I", 6, 4)
        for value in range(6):
            writer.add("d", float(value), 8)
        record = MODULE.decode_float64_multi_array(bytes(writer.data), 456)
        self.assertEqual(record.values, (0.0, 1.0, 2.0, 3.0, 4.0, 5.0))

    def test_integer_second_nearest_neighbor(self):
        vector = MODULE.TimedVector
        positions = [vector(950_000_000, (1.0,) * 3), vector(2_040_000_000, (2.0,) * 3)]
        rss = [vector(980_000_000, (1.0,) * 6), vector(2_030_000_000, (2.0,) * 6)]
        rows = list(MODULE.synchronized_rows(positions, rss, 100_000_000))
        self.assertEqual([row[0] for row in rows], [1, 2])
        self.assertEqual(rows[0][1].bag_ns, 950_000_000)
        self.assertEqual(rows[0][2].bag_ns, 980_000_000)

    def test_midpoint_selection_shifts_both_topics_and_coverage(self):
        vector = MODULE.TimedVector
        times = [1_200_000_000, 1_510_000_000, 2_490_000_000, 3_200_000_000]
        positions = [vector(t + 5_000_000, (float(i),) * 3) for i, t in enumerate(times)]
        rss = [vector(t, (float(i),) * 6) for i, t in enumerate(times)]
        rows = list(MODULE.synchronized_rows(positions, rss, 20_000_000, 500_000_000))
        # Corrected coverage is ~0.7..2.7 s, not publication coverage ~1.2..3.2 s.
        self.assertEqual([row[0] for row in rows], [1, 2])
        self.assertEqual([row[2].bag_ns for row in rows], [1_510_000_000, 2_490_000_000])
        self.assertEqual([row[1].values[0] for row in rows], [1.0, 2.0])
        # Tolerance applies after correction: the first position is 15 ms late.
        strict = list(MODULE.synchronized_rows(positions, rss, 10_000_000, 500_000_000))
        self.assertEqual([row[0] for row in strict], [2])
        self.assertEqual(rss[1].bag_ns, 1_510_000_000)  # Preserve source timestamps.

    def test_cli_scales_rss_and_reselects_frames_without_repeated_scaling(self):
        with tempfile.TemporaryDirectory() as directory:
            bag = Path(directory) / 'sample.db3'
            output = Path(directory) / 'export.txt'
            with contextlib.closing(sqlite3.connect(bag)) as connection, connection:
                connection.executescript(
                    'CREATE TABLE topics (id INTEGER, name TEXT, type TEXT, serialization_format TEXT);'
                    'CREATE TABLE messages (id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB);'
                )
                connection.executemany('INSERT INTO topics VALUES (?, ?, ?, ?)', [
                    (1, MODULE.POSITION_TOPIC, MODULE.POSITION_TYPE, 'cdr'),
                    (2, MODULE.RSS_TOPIC, MODULE.RSS_TYPE, 'cdr'),
                ])
                # Include frames near the old whole-second targets to catch wrong selection.
                for i, timestamp in enumerate((800_000_000, 1_010_000_000, 1_510_000_000,
                                               2_010_000_000, 2_490_000_000, 2_700_000_000)):
                    point = Writer()
                    point.add('i', timestamp // 1_000_000_000, 4)
                    point.add('I', timestamp % 1_000_000_000, 4)
                    point.string('map')
                    for value in (float(i), float(i + 10), float(i + 20)):
                        point.add('d', value, 8)
                    rss = Writer()
                    rss.add('I', 0, 4)  # Empty layout dimensions.
                    rss.add('I', 0, 4)  # data_offset
                    rss.add('I', 6, 4)
                    for led in range(6):
                        rss.add('d', 1.27 * (i + led + 1), 8)
                    connection.executemany(
                        'INSERT INTO messages (topic_id, timestamp, data) VALUES (?, ?, ?)',
                        [(1, timestamp + 5_000_000, bytes(point.data)),
                         (2, timestamp, bytes(rss.data))],
                    )
            arguments = [str(bag), str(output)]
            with contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(MODULE.main(arguments), 0)
                first_output = output.read_bytes()
                self.assertEqual(MODULE.main(arguments), 0)
            self.assertEqual(output.read_bytes(), first_output)
            rows = [[float(field) for field in line.split()] for line in output.read_text().splitlines()]
            self.assertEqual([row[0] for row in rows], [1.0, 2.0])
            for row, frame_index in zip(rows, (2, 4)):
                self.assertEqual(len(row), 16)
                self.assertEqual(row[1:4], [frame_index, frame_index + 10, frame_index + 20])
                self.assertEqual(row[4:10], [frame_index + led + 1 for led in range(6)])
                self.assertEqual(tuple(row[10:]), MODULE.FIXED_ERRORS)
            with contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(MODULE.main(arguments + ['--fft-window-duration', '0']), 0)
            rows = [[float(field) for field in line.split()] for line in output.read_text().splitlines()]
            self.assertEqual([row[1] for row in rows], [1.0, 3.0])
            self.assertEqual([row[4] for row in rows], [2.0, 4.0])


if __name__ == "__main__":
    unittest.main()
