import importlib.util
import io
import struct
import sys
import unittest
from dataclasses import replace
from pathlib import Path


SCRIPT = Path(__file__).parents[1] / "script" / "export_rosbag_imu.py"
SPEC = importlib.util.spec_from_file_location("export_rosbag_imu", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)


def cdr_imu(frame_id="imu_link"):
    data = bytearray(b"\x00\x01\x00\x00")
    base = 4

    def align(size):
        data.extend(b"\x00" * (-((len(data) - base) % size) % size))

    def add(code, value, alignment):
        align(alignment)
        data.extend(struct.pack("<" + code, value))

    add("i", 12, 4)
    add("I", 345_000_000, 4)
    encoded = frame_id.encode() + b"\x00"
    add("I", len(encoded), 4)
    data.extend(encoded)
    for value in (0.0, 0.0, 0.0, 1.0):
        add("d", value, 8)
    for _ in range(9):
        add("d", 0.0, 8)
    for value in (1.0, 2.0, 3.0):
        add("d", value, 8)
    for _ in range(9):
        add("d", 0.0, 8)
    for value in (4.0, 5.0, 6.0):
        add("d", value, 8)
    for _ in range(9):
        add("d", 0.0, 8)
    return bytes(data)


class ExportRosbagImuTest(unittest.TestCase):
    def test_decode_imu_cdr(self):
        record = MODULE.decode_imu_cdr(cdr_imu(), 99)
        self.assertEqual(record.header_ns, 12_345_000_000)
        self.assertEqual(record.bag_ns, 99)
        self.assertEqual(record.frame_id, "imu_link")
        self.assertEqual(record.orientation, (0.0, 0.0, 0.0, 1.0))
        self.assertTrue(record.orientation_available)
        self.assertEqual(record.angular_velocity, (1.0, 2.0, 3.0))
        self.assertEqual(record.linear_acceleration, (4.0, 5.0, 6.0))

    def test_coordinate_conversions(self):
        self.assertEqual(MODULE.to_enu((1.0, 2.0, 3.0), "ENU"), (1.0, 2.0, 3.0))
        self.assertEqual(MODULE.to_enu((1.0, 2.0, 3.0), "NED"), (2.0, 1.0, -3.0))
        self.assertEqual(MODULE.to_enu((1.0, 2.0, 3.0), "NWU"), (-2.0, 1.0, 3.0))

    def test_quaternion_rotation(self):
        # +90 degrees around ENU z maps x to y.
        root_half = 2.0 ** -0.5
        rotated = MODULE.rotate_by_quaternion(
            (1.0, 0.0, 0.0), (0.0, 0.0, root_half, root_half)
        )
        self.assertAlmostEqual(rotated[0], 0.0, places=12)
        self.assertAlmostEqual(rotated[1], 1.0, places=12)
        self.assertAlmostEqual(rotated[2], 0.0, places=12)

    def test_epoch_timestamp_format_keeps_nanoseconds(self):
        self.assertEqual(
            MODULE.format_nanoseconds(1_789_727_427_234_036_219, 9),
            "1789727427.234036219",
        )
        self.assertEqual(MODULE.format_nanoseconds(1_234_567_890, 6), "1.234568")

    def test_default_export_keeps_body_vectors(self):
        args = MODULE.parse_args([str(SCRIPT), 'unused_output.txt'])
        self.assertEqual(args.output_frame, 'body')
        record = replace(
            MODULE.decode_imu_cdr(cdr_imu(), 99),
            orientation=(0.0, 0.0, 2 ** -0.5, 2 ** -0.5),
            orientation_available=False,
        )
        stream = io.BytesIO()
        MODULE.write_records([record], stream, time_source=args.time_source,
                             relative=args.relative_time, output_frame=args.output_frame,
                             input_coordinates='NED', precision=args.precision)
        fields = stream.getvalue().decode().split()
        self.assertEqual(fields[0], '12.345000000')
        self.assertEqual([float(v) for v in fields[1:]], [1, 2, 3, 4, 5, 6])

    def test_explicit_enu_export_rotates_vectors(self):
        args = MODULE.parse_args([str(SCRIPT), 'unused_output.txt', '--output-frame', 'enu'])
        record = replace(
            MODULE.decode_imu_cdr(cdr_imu(), 99),
            orientation=(0.0, 0.0, 2 ** -0.5, 2 ** -0.5),
        )
        stream = io.BytesIO()
        MODULE.write_records([record], stream, time_source=args.time_source,
                             relative=args.relative_time, output_frame=args.output_frame,
                             input_coordinates=args.input_coordinates, precision=args.precision)
        fields = stream.getvalue().decode().split()
        self.assertEqual([float(v) for v in fields[1:]], [-2, 1, 3, -5, 4, 6])


if __name__ == "__main__":
    unittest.main()
