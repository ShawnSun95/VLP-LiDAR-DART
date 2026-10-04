import importlib.util
import contextlib
import io
import sqlite3
import struct
import sys
import tempfile
import unittest
from pathlib import Path

import yaml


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

    def test_cli_preserves_rss_and_reselects_frames_without_scaling(self):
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
                        rss.add('d', float(i + led + 1), 8)
                    connection.executemany(
                        'INSERT INTO messages (topic_id, timestamp, data) VALUES (?, ?, ?)',
                        [(1, timestamp + 5_000_000, bytes(point.data)),
                         (2, timestamp, bytes(rss.data))],
                    )
            arguments = [str(bag), str(output), '--no-config']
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


class FusionConfigExportTest(unittest.TestCase):
    BASE = 1_790_000_000
    CHANGED_KEYS = {'imufile', 'vlpfile', 'outputpath', 'starttime', 'endtime', 'initpos'}

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.bag = self.root / 'sample.db3'
        self.output = self.root / 'vlp_position_rss_1hz.txt'
        self.imu = self.root / 'imu_body.txt'
        self.config = self.root / 'ob_gins_vlp.yaml'
        with contextlib.closing(sqlite3.connect(self.bag)) as connection, connection:
            connection.executescript(
                'CREATE TABLE topics (id INTEGER, name TEXT, type TEXT, serialization_format TEXT);'
                'CREATE TABLE messages (id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB);'
            )
            connection.executemany('INSERT INTO topics VALUES (?, ?, ?, ?)', [
                (1, MODULE.POSITION_TOPIC, MODULE.POSITION_TYPE, 'cdr'),
                (2, MODULE.RSS_TOPIC, MODULE.RSS_TYPE, 'cdr'),
            ])
            for index, offset in enumerate((800_000_000, 1_510_000_000, 2_490_000_000,
                                            3_500_000_000, 4_510_000_000, 5_600_000_000)):
                timestamp = self.BASE * 1_000_000_000 + offset
                point = Writer()
                point.add('i', timestamp // 1_000_000_000, 4)
                point.add('I', timestamp % 1_000_000_000, 4)
                point.string('map')
                for value in (index + 0.123456789, index + 10.987654321, index + 20.456789123):
                    point.add('d', value, 8)
                rss = Writer()
                rss.add('I', 0, 4)
                rss.add('I', 0, 4)
                rss.add('I', 6, 4)
                for led in range(6):
                    rss.add('d', float(index + led + 1), 8)
                connection.executemany(
                    'INSERT INTO messages (topic_id, timestamp, data) VALUES (?, ?, ?)',
                    [(1, timestamp + 5_000_000, bytes(point.data)),
                     (2, timestamp, bytes(rss.data))],
                )

    def write_imu(self, first=None, last=None):
        first = first or f'{self.BASE + 2}.000000001'
        last = last or f'{self.BASE + 4}.999999999'
        self.imu.write_text(f'{first}\t0\t0\t0\t0\t0\t9.8\n'
                            f'{last}\t0\t0\t0\t0\t0\t9.8\n', encoding='ascii')

    def run_export(self, extra=()):
        stderr = io.StringIO()
        with contextlib.redirect_stderr(stderr):
            result = MODULE.main([str(self.bag), str(self.output), *map(str, extra)])
        return result, stderr.getvalue()

    def test_default_config_uses_common_epochs_and_preserves_other_parameters(self):
        self.write_imu()
        result, stderr = self.run_export()
        self.assertEqual(result, 0, stderr)
        exported = yaml.safe_load(self.config.read_text())
        template = yaml.safe_load(MODULE.DEFAULT_CONFIG_TEMPLATE.read_text())
        self.assertEqual(
            {key: value for key, value in exported.items() if key not in self.CHANGED_KEYS},
            {key: value for key, value in template.items() if key not in self.CHANGED_KEYS},
        )
        # A float would round BASE+2.000000001 down and incorrectly include epoch 2.
        self.assertEqual(exported['starttime'], self.BASE + 3)
        self.assertEqual(exported['endtime'], self.BASE + 4)
        self.assertEqual(exported['imufile'], str(self.imu.resolve()))
        self.assertEqual(exported['vlpfile'], str(self.output.resolve()))
        self.assertEqual(exported['outputpath'], str(self.root / 'ob_gins_output'))
        self.assertTrue(Path(exported['outputpath']).is_dir())
        rows = [line.split() for line in self.output.read_text().splitlines()]
        self.assertEqual([int(float(row[0])) for row in rows], [self.BASE + i for i in range(1, 6)])
        initial = next(row for row in rows if int(float(row[0])) == exported['starttime'])
        self.assertEqual(exported['initpos'], [float(initial[i]) for i in (2, 1, 3)])
        self.assertEqual(exported['initpos'], [13.987654, 3.123457, 23.456789])
        # Retain every unmodified line, including comments and nested parameters.
        for old_line, new_line in zip(MODULE.DEFAULT_CONFIG_TEMPLATE.read_text().splitlines(),
                                      self.config.read_text().splitlines()):
            if old_line.split(':', 1)[0] not in self.CHANGED_KEYS:
                self.assertEqual(old_line, new_line)
        self.assertIn('generated OB_GINS_VLP config', stderr)
        first_data, first_config = self.output.read_bytes(), self.config.read_bytes()
        self.assertEqual(self.run_export()[0], 0)
        self.assertEqual(self.output.read_bytes(), first_data)
        self.assertEqual(self.config.read_bytes(), first_config)

    def test_overrides_preserve_comments_and_quote_paths(self):
        special_dir = self.root / 'sensor\'s data "A" # run'
        self.imu = special_dir / 'custom_imu.txt'
        self.imu.parent.mkdir()
        self.write_imu()
        self.output = special_dir / 'custom_vlp.txt'
        self.config = self.root / 'separate_config' / 'run.yaml'
        template = self.root / 'custom_template.yaml'
        text = MODULE.DEFAULT_CONFIG_TEMPLATE.read_text().replace(
            'imufile: "dataset/260918/1/imu_body.txt"',
            'imufile: "old # path.txt"  # keep this comment',
        ).replace('windows: 10', 'windows: 12')
        text += '\ncustom:\n    initpos: [9, 8, 7]\n'
        template.write_bytes(text.replace('\n', '\r\n').encode('utf-8'))
        result, stderr = self.run_export([
            '--imu-file', self.imu, '--config-template', template,
            '--config-output', self.config, '--precision', 3,
        ])
        self.assertEqual(result, 0, stderr)
        exported = yaml.safe_load(self.config.read_text())
        self.assertEqual(exported['windows'], 12)
        self.assertEqual(exported['custom']['initpos'], [9, 8, 7])
        self.assertEqual(exported['imufile'], str(self.imu.resolve()))
        self.assertEqual(exported['vlpfile'], str(self.output.resolve()))
        self.assertEqual(exported['initpos'], [13.988, 3.123, 23.457])
        self.assertIn(b'  # keep this comment\r\n', self.config.read_bytes())
        self.assertEqual(template.read_bytes(), text.replace('\n', '\r\n').encode('utf-8'))

    def test_no_config_does_not_require_imu_or_template(self):
        result, stderr = self.run_export(['--no-config', '--config-template', self.root / 'missing.yaml'])
        self.assertEqual(result, 0, stderr)
        self.assertTrue(self.output.is_file())
        self.assertFalse(self.config.exists())
        self.assertFalse((self.root / 'ob_gins_output').exists())

    def test_missing_imu_does_not_create_exports(self):
        result, stderr = self.run_export()
        self.assertEqual(result, 1)
        self.assertIn('imu_body.txt', stderr)
        self.assertFalse(self.output.exists())
        self.assertFalse(self.config.exists())

    def test_invalid_imu_or_overlap_preserves_existing_exports(self):
        self.output.write_bytes(b'previous VLP export\n')
        self.config.write_bytes(b'previous YAML export\n')
        cases = {
            'empty': '',
            'bad_columns': f'{self.BASE}\t0\n',
            'invalid_time': 'invalid\t0\t0\t0\t0\t0\t0\n',
            'non_finite': 'NaN\t0\t0\t0\t0\t0\t0\n',
            'backwards': f'{self.BASE + 4}\t0\t0\t0\t0\t0\t0\n'
                         f'{self.BASE + 2}\t0\t0\t0\t0\t0\t0\n',
            'no_overlap': '0\t0\t0\t0\t0\t0\t0\n1\t0\t0\t0\t0\t0\t0\n',
            # Epoch 4 is outside the IMU range by one nanosecond.
            'single_epoch': f'{self.BASE + 2}.000000001\t0\t0\t0\t0\t0\t0\n'
                            f'{self.BASE + 3}.999999999\t0\t0\t0\t0\t0\t0\n',
        }
        for name, text in cases.items():
            with self.subTest(name=name):
                self.imu.write_text(text, encoding='ascii')
                result, stderr = self.run_export()
                self.assertEqual(result, 1, stderr)
                self.assertEqual(self.output.read_bytes(), b'previous VLP export\n')
                self.assertEqual(self.config.read_bytes(), b'previous YAML export\n')

    def test_invalid_template_does_not_create_exports(self):
        self.write_imu()
        template = self.root / 'invalid_template.yaml'
        original = MODULE.DEFAULT_CONFIG_TEMPLATE.read_text()
        cases = (
            original.replace('endtime:', '# endtime:'),
            original + '\ninitpos: [1, 2, 3]\n',
            original.replace('initpos: [ 2.79, 5.64, 0.88]', 'initpos: [\n 2.79, 5.64, 0.88]'),
        )
        for index, text in enumerate(cases):
            with self.subTest(case=index):
                template.write_text(text)
                result, stderr = self.run_export(['--config-template', template])
                self.assertEqual(result, 1, stderr)
                self.assertFalse(self.output.exists())
                self.assertFalse(self.config.exists())

    def test_output_paths_cannot_overwrite_inputs_or_each_other(self):
        self.write_imu()
        template = self.root / 'template.yaml'
        template.write_bytes(MODULE.DEFAULT_CONFIG_TEMPLATE.read_bytes())
        arguments = [str(self.bag), str(self.output), '--config-template', str(template)]
        for destination in (self.bag, self.imu, template, self.output):
            with self.subTest(destination=destination), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as raised:
                    MODULE.main(arguments + ['--config-output', str(destination)])
                self.assertEqual(raised.exception.code, 2)
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            MODULE.main([str(self.bag), str(self.imu)])
        self.assertEqual(template.read_bytes(), MODULE.DEFAULT_CONFIG_TEMPLATE.read_bytes())
        self.assertFalse(self.output.exists())


if __name__ == "__main__":
    unittest.main()
