#!/usr/bin/python3
"""ROS 2 VLP serial acquisition, FFT/RSS and optional position estimation."""
import csv
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
import serial
from serial.tools import list_ports
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Float64, Float64MultiArray, MultiArrayDimension

from utils import SampleParser, load_vlp_config, process_window, solve_position


class VlpSerialNode(Node):
    def __init__(self):
        super().__init__('vlp_serial')
        default_config = str(Path(get_package_share_directory('vlp_serial')) /
                             'config' / 'VLP_parameter.yaml')
        defaults = {
            'port': 'auto', 'baud_rate': 115200, 'config_file': default_config,
            'dtr': True, 'rts': False,
            'frame_id': 'map', 'enable_position': True,
            'use_hamming': True,
            'initial_position': [4.5604, 0.7996, 1.0],
            'lower_bounds': [0.0, 0.0, 0.0], 'upper_bounds': [10.0, 8.0, 3.0],
            'save_data': False, 'record_dir': str(Path.home() / 'vlp_records'),
            'reconnect_interval': 2.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.cfg = load_vlp_config(self.get_parameter('config_file').value)
        self.port = self.get_parameter('port').value
        self.baud = self.get_parameter('baud_rate').value
        self.dtr = self.get_parameter('dtr').value
        self.rts = self.get_parameter('rts').value
        self.position_enabled = self.get_parameter('enable_position').value
        self.use_hamming = self.get_parameter('use_hamming').value
        self.frame_id = self.get_parameter('frame_id').value
        self.position = np.array(self.get_parameter('initial_position').value, dtype=float)
        self.lower = np.array(self.get_parameter('lower_bounds').value, dtype=float)
        self.upper = np.array(self.get_parameter('upper_bounds').value, dtype=float)
        interval = self.get_parameter('reconnect_interval').value
        if self.baud <= 0 or interval <= 0 or not np.isfinite(interval):
            raise ValueError('baud_rate and reconnect_interval must be positive')
        if self.position_enabled:
            if not all(key in self.cfg for key in ('LED', 'a', 'M')):
                raise ValueError('Positioning requires LED and calibration.dynamic in config_file')
            if self.cfg['Nled'] < 3:
                raise ValueError('3D positioning requires at least 3 LEDs')
            if any(v.shape != (3,) or not np.isfinite(v).all()
                   for v in (self.position, self.lower, self.upper)):
                raise ValueError('Position and bounds must each contain 3 finite values')
            if (np.any(self.lower >= self.upper) or np.any(self.position < self.lower)
                    or np.any(self.position > self.upper)):
                raise ValueError('Invalid position bounds or initial position')
        self.parser = SampleParser()
        self.ser = None
        self.last_data_time = time.monotonic()
        self.idle_warned = False
        self.raw_file = None
        self.rss_file = None
        self.rss_writer = None
        self.rss_pub = self.create_publisher(Float64MultiArray, 'vlp/rss', 10)
        self.mean_pub = self.create_publisher(Float64, 'vlp/mean', 10)
        self.spectrum_pub = self.create_publisher(Float64MultiArray, 'vlp/spectrum', 10)
        self.raw_pub = self.create_publisher(Float64MultiArray, 'vlp/raw', 10)
        self.position_pub = self.create_publisher(PointStamped, 'vlp/position', 10)
        if self.get_parameter('save_data').value:
            directory = Path(self.get_parameter('record_dir').value).expanduser()
            directory.mkdir(parents=True, exist_ok=True)
            stem = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
            self.raw_file = (directory / f'{stem}_light.bin').open('xb')
            try:
                self.rss_file = (directory / f'{stem}_rss.csv').open('x', newline='')
            except Exception:
                self.raw_file.close()
                raise
            self.rss_writer = csv.writer(self.rss_file)
            self.rss_writer.writerow(['stamp_ns', 'mean'] +
                                     [f'rss_{i + 1}' for i in range(self.cfg['Nled'])])
            self.get_logger().info(f'Recording to {directory}')
        self.create_timer(0.01, self.poll_serial)
        self.create_timer(interval, self.connect_serial)
        self.get_logger().info(
            f'FFT: {self.cfg["window_size"]} samples, fs={self.cfg["Receive_freq"]} Hz; '
            f'window={"Hamming" if self.use_hamming else "none"}; '
            f'positioning={self.position_enabled}')
        self.connect_serial()

    def connect_serial(self):
        if self.ser is not None:
            return
        try:
            port = self.port
            if port == 'auto':
                candidates = {p.device for p in list_ports.comports()
                              if (p.vid, p.pid) == (0x1A86, 0x7523)}
                # pyserial's default glob omits the WCH vendor driver's tty names.
                for device in Path('/dev').glob('ttyCH341USB*'):
                    sys_device = (Path('/sys/class/tty') / device.name / 'device').resolve()
                    for parent in (sys_device, *sys_device.parents):
                        vendor, product = parent / 'idVendor', parent / 'idProduct'
                        if vendor.is_file() and product.is_file():
                            if (vendor.read_text().strip(), product.read_text().strip()) == ('1a86', '7523'):
                                candidates.add(str(device))
                            break
                candidates = sorted(candidates)
                if len(candidates) != 1:
                    raise serial.SerialException(
                        f'Expected one CH340, found {candidates}; set port explicitly if needed')
                port = candidates[0]
            # Set control lines before opening, matching the working raw reader.
            connection = serial.Serial(port=None, baudrate=self.baud, timeout=0,
                                       bytesize=8, parity='N', stopbits=1, exclusive=True,
                                       xonxoff=False, rtscts=False, dsrdtr=False)
            connection.dtr = self.dtr
            connection.rts = self.rts
            connection.port = port
            connection.open()
            self.ser = connection
            self.parser.reset()
            self.last_data_time = time.monotonic()
            self.idle_warned = False
            self.get_logger().info(
                f'Connected to {port}: {self.baud} 8N1, DTR={self.dtr}, RTS={self.rts}')
        except (serial.SerialException, OSError) as exc:
            self.get_logger().warning(f'Serial unavailable; will retry: {exc}')

    def poll_serial(self):
        if self.ser is None:
            return
        try:
            data = self.ser.read(min(self.ser.in_waiting, 16384))
        except (serial.SerialException, OSError) as exc:
            self.get_logger().warning(f'Serial disconnected: {exc}')
            self.ser.close()
            self.ser = None
            self.parser.reset()
            return
        if data:
            self.last_data_time = time.monotonic()
            self.idle_warned = False
            if self.raw_file:
                self.raw_file.write(data)
            previous = self.parser.invalid_tokens
            self.parser.feed(data)
            if self.parser.invalid_tokens != previous:
                self.get_logger().warning('Malformed ADC token; discarded incomplete FFT window')
        elif not self.idle_warned and time.monotonic() - self.last_data_time > 5.0:
            self.get_logger().warning(
                'Serial is open but no bytes received for 5 seconds; check ADC transmission')
            self.idle_warned = True
        size = self.cfg['window_size']
        if len(self.parser.samples) > size * 10:
            self.parser.samples.clear()
            self.get_logger().warning('Processing backlog exceeded 10 windows; cleared backlog')
        for _ in range(2):
            samples = self.parser.pop_window(size, self.cfg['hop_size'])
            if samples is None:
                break
            self.publish_window(samples)

    @staticmethod
    def array_message(values, label):
        msg = Float64MultiArray()
        msg.data = [float(value) for value in values]
        msg.layout.dim = [MultiArrayDimension(label=label, size=len(values), stride=len(values))]
        return msg

    def publish_window(self, samples):
        mag, rss, mean = process_window(samples, self.cfg, use_hamming=self.use_hamming)
        stamp = self.get_clock().now()
        self.rss_pub.publish(self.array_message(rss, 'LED order: config fhz'))
        self.spectrum_pub.publish(self.array_message(
            mag, f'rfft: bin_hz={self.cfg["Receive_freq"] / len(samples):g}'))
        self.mean_pub.publish(Float64(data=mean))
        self.raw_pub.publish(self.array_message(
            samples, f'ADC samples at {self.cfg["Receive_freq"]:g} Hz'))
        if self.rss_writer:
            self.rss_writer.writerow([stamp.nanoseconds, mean, *rss.tolist()])
            self.rss_file.flush()
            self.raw_file.flush()
        if self.position_enabled:
            try:
                result = solve_position(rss, self.cfg, self.position, self.lower, self.upper)
                if not result.success or not np.isfinite(result.x).all():
                    self.get_logger().warning('Position solver failed; no position published')
                    return
                self.position = result.x
                msg = PointStamped()
                msg.header.stamp = stamp.to_msg()
                msg.header.frame_id = self.frame_id
                msg.point.x, msg.point.y, msg.point.z = map(float, self.position)
                self.position_pub.publish(msg)
            except (ValueError, FloatingPointError) as exc:
                self.get_logger().warning(f'Position solver failed: {exc}')

    def destroy_node(self):
        if self.ser is not None:
            self.ser.close()
        for stream in (self.raw_file, self.rss_file):
            if stream is not None:
                stream.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VlpSerialNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
