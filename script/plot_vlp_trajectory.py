#!/usr/bin/python3
"""Display VLP trajectory, raw ADC, FFT and 6-LED RSS from ROS topics."""
from collections import deque
from pathlib import Path
import time

import matplotlib.pyplot as plt
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Float64MultiArray
from ament_index_python.packages import get_package_share_directory
import yaml


class TrajectoryPlotter(Node):
    def __init__(self):
        super().__init__('vlp_trajectory_plot')
        config = str(Path(get_package_share_directory('vlp_serial')) /
                     'config' / 'VLP_parameter.yaml')
        for name, value in {'topic': '/vlp/position', 'rss_topic': '/vlp/rss',
                            'spectrum_topic': '/vlp/spectrum', 'raw_topic': '/vlp/raw',
                            'history_seconds': 60.0, 'max_points': 10000, 'frame_id': 'map',
                            'config_file': config}.items():
            self.declare_parameter(name, value)
        self.history = float(self.get_parameter('history_seconds').value)
        count = self.get_parameter('max_points').value
        if not np.isfinite(self.history) or self.history <= 0 or count < 2:
            raise ValueError('history_seconds must be positive; max_points must be >= 2')
        self.points = deque(maxlen=count)
        self.rss_hist = deque(maxlen=count)
        self.spectrum = None
        self.raw_samples = None
        self.frame = self.get_parameter('frame_id').value
        self.topic = self.get_parameter('topic').value
        self.rss_topic = self.get_parameter('rss_topic').value
        self.spectrum_topic = self.get_parameter('spectrum_topic').value
        self.raw_topic = self.get_parameter('raw_topic').value
        self.last_received = None
        self.last_stamp = None
        self.last_point = None
        self.frame_warning = None
        with open(self.get_parameter('config_file').value, encoding='utf-8') as stream:
            raw = yaml.safe_load(stream)
        leds = np.asarray(raw['LED'], dtype=float)
        if leds.ndim != 2 or leds.shape[1] != 3 or not np.isfinite(leds).all():
            raise ValueError('LED configuration must contain finite XYZ coordinates')
        self.leds = leds
        self.nled = int(raw['nLED'])
        self.send_freq = np.asarray(raw['fhz'], dtype=float)
        fs = float(raw['fft']['fs'])
        size = round(fs * float(raw['fft']['window_duration']))
        self.freqs = np.arange(size // 2 + 1) * fs / size

        self.fig = plt.figure(figsize=(14, 8))
        self.fig.canvas.manager.set_window_title('VLP-LiDAR-DART | VLP trajectory and signals')
        grid = self.fig.add_gridspec(3, 2, width_ratios=[1.0, 1.2],
                                     hspace=0.55, wspace=0.22)
        self.window_seconds = size / fs
        self.fft_trim = 5
        self.ax = self.fig.add_subplot(grid[:, 0])
        self.ax_raw = self.fig.add_subplot(grid[0, 1])
        self.ax_fft = self.fig.add_subplot(grid[1, 1])
        self.ax_rss = self.fig.add_subplot(grid[2, 1])

        self.ax.scatter(leds[:, 0], leds[:, 1], marker='x', color='black', label='LEDs')
        for i, (x, y, _) in enumerate(leds):
            self.ax.annotate(f'LED {i + 1}', (x, y), xytext=(5, 5), textcoords='offset points')
        self.line, = self.ax.plot([], [], '-', color='tab:blue', linewidth=1.5, label='Trajectory')
        self.current, = self.ax.plot([], [], 'o', color='tab:red', markersize=7, label='Latest')
        self.status = self.fig.text(0.06, 0.04, f'Waiting for {self.topic} ...', fontsize=10)
        self.ax.set(xlabel='X (m)', ylabel='Y (m)',
                    title=f'VLP trajectory — last {self.history:g} s | frame: {self.frame}')
        self.ax.set_aspect('equal', adjustable='box')
        self.ax.grid(True, alpha=0.3)
        self.ax.legend(loc='upper right')

        self.raw_time = np.arange(size) / fs
        self.raw_line, = self.ax_raw.plot([], [], '-', color='tab:purple', linewidth=0.6)
        self.ax_raw.set(xlabel='Time within window (s)', ylabel='ADC',
                        title=f'Raw ADC — latest {self.window_seconds:g} s window ({self.raw_topic})')
        self.ax_raw.set_xlim(0, self.window_seconds)
        self.ax_raw.grid(True, alpha=0.3)

        self.fft_line, = self.ax_fft.plot([], [], '-', color='tab:blue', linewidth=0.8)
        for f in self.send_freq:
            self.ax_fft.axvline(f, color='tab:green', linestyle=':', alpha=0.5, linewidth=0.8)
        self.ax_fft.set(xlabel='Frequency (Hz)', ylabel='Magnitude',
                        title=f'FFT spectrum — {self.spectrum_topic}')
        self.ax_fft.set_xlim(0, self.freqs[-1])
        self.ax_fft.grid(True, alpha=0.3)

        self.rss_lines = [self.ax_rss.plot([], [], linewidth=1.0,
                                           label=f'LED {i + 1} ({self.send_freq[i]:g} Hz)')[0]
                          for i in range(self.nled)]
        self.ax_rss.set(xlabel='Time (s ago)', ylabel='RSS',
                        title=f'6-LED RSS — {self.rss_topic}')
        self.ax_rss.set_xlim(-self.history, 0)
        self.ax_rss.grid(True, alpha=0.3)
        self.ax_rss.legend(loc='upper right', ncol=2, fontsize=8)

        self.fig.canvas.mpl_connect('key_press_event', self.on_key)
        self.subscription = self.create_subscription(
            PointStamped, self.topic, self.on_position, qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, self.rss_topic, self.on_rss, 10)
        self.create_subscription(Float64MultiArray, self.spectrum_topic, self.on_spectrum, 10)
        self.create_subscription(Float64MultiArray, self.raw_topic, self.on_raw, 10)
        self.get_logger().info(
            f'Listening to {self.topic}, {self.raw_topic}, {self.rss_topic}, {self.spectrum_topic}; '
            'press C to clear, close window to exit')
        self.refresh()

    def on_key(self, event):
        if event.key in ('c', 'C'):
            self.points.clear()
            self.rss_hist.clear()
            self.spectrum = None
            self.raw_samples = None
            self.last_point = None
            self.last_received = None
            self.last_stamp = None

    def on_position(self, msg):
        if msg.header.frame_id != self.frame:
            if self.frame_warning != msg.header.frame_id:
                self.get_logger().warning(
                    f'Ignoring frame {msg.header.frame_id!r}; expected {self.frame!r}')
            self.frame_warning = msg.header.frame_id
            return
        xyz = (msg.point.x, msg.point.y, msg.point.z)
        if not np.isfinite(xyz).all():
            return
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        now = time.monotonic()
        if ((self.last_stamp is not None and stamp < self.last_stamp) or
                (self.last_received is not None and now - self.last_received > 2.0)):
            self.points.clear()
        self.last_stamp = stamp
        self.last_received = now
        self.last_point = xyz
        self.frame_warning = None
        self.points.append((now, *xyz))

    def on_raw(self, msg):
        values = np.asarray(msg.data, dtype=float)
        if values.shape == self.raw_time.shape and np.isfinite(values).all():
            self.raw_samples = values

    def on_rss(self, msg):
        values = np.asarray(msg.data, dtype=float)
        if values.shape == (self.nled,) and np.isfinite(values).all():
            self.rss_hist.append((time.monotonic(), values))

    def on_spectrum(self, msg):
        values = np.asarray(msg.data, dtype=float)
        if values.shape == self.freqs.shape and np.isfinite(values).all():
            self.spectrum = values

    def prune(self, now):
        cutoff = now - self.history
        for history in (self.points, self.rss_hist):
            while history and history[0][0] < cutoff:
                history.popleft()

    def refresh(self):
        now = time.monotonic()
        self.prune(now)
        xy = np.asarray([(p[1], p[2]) for p in self.points]).reshape(-1, 2)
        self.line.set_data(xy[:, 0], xy[:, 1])
        if len(xy):
            self.current.set_data([xy[-1, 0]], [xy[-1, 1]])
        else:
            self.current.set_data([], [])
        bounds = np.vstack((self.leds[:, :2], xy))
        lower, upper = bounds.min(axis=0) - 0.5, bounds.max(axis=0) + 0.5
        self.ax.set_xlim(lower[0], upper[0])
        self.ax.set_ylim(lower[1], upper[1])
        if self.frame_warning is not None:
            text = f'Frame mismatch: received {self.frame_warning!r}, expected {self.frame!r}'
        elif self.last_point is None:
            text = f'Waiting for {self.topic} ...'
        else:
            x, y, z = self.last_point
            age = now - self.last_received
            state = 'LIVE' if age < 2.0 else f'NO NEW DATA ({age:.1f} s)'
            text = f'{state} | X={x:.3f}  Y={y:.3f}  Z={z:.3f} m | {len(xy)} points'
        self.status.set_text(text + '\nPress C to clear history')

        if self.raw_samples is not None:
            self.raw_line.set_data(self.raw_time, self.raw_samples)
            self.ax_raw.relim()
            self.ax_raw.autoscale_view(scalex=False, scaley=True)

        if self.rss_hist:
            rss_t = np.asarray([t for t, _ in self.rss_hist]) - now
            rss_v = np.asarray([v for _, v in self.rss_hist])
            for i, line in enumerate(self.rss_lines):
                line.set_data(rss_t, rss_v[:, i])
            self.ax_rss.relim()
            self.ax_rss.autoscale_view(scalex=False, scaley=True)

        if self.spectrum is not None:
            k = self.fft_trim
            self.fft_line.set_data(self.freqs[k:-k], self.spectrum[k:-k])
            self.ax_fft.set_xlim(self.freqs[k], self.freqs[-1 - k])
            self.ax_fft.relim()
            self.ax_fft.autoscale_view(scalex=False, scaley=True)

        self.fig.canvas.draw_idle()


def main():
    rclpy.init()
    node = None
    try:
        if 'agg' == plt.get_backend().lower():
            raise RuntimeError('No interactive Matplotlib backend. Run in a desktop terminal with DISPLAY set.')
        node = TrajectoryPlotter()
        plt.show(block=False)
        last_refresh = 0.0
        while rclpy.ok() and plt.fignum_exists(node.fig.number):
            # Service multiple queued messages, refresh the figure once per second.
            for _ in range(10):
                rclpy.spin_once(node, timeout_sec=0.0)
            now = time.monotonic()
            if now - last_refresh >= 1.0:
                node.refresh()
                last_refresh = now
            plt.pause(0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            plt.close(node.fig)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
