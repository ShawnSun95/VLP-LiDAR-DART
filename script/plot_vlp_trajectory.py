#!/usr/bin/python3
"""Display VLP XY trajectory by subscribing to PointStamped; no serial access."""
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
from ament_index_python.packages import get_package_share_directory
import yaml


class TrajectoryPlotter(Node):
    def __init__(self):
        super().__init__('vlp_trajectory_plot')
        config = str(Path(get_package_share_directory('vlp_serial')) /
                     'config' / 'VLP_parameter.yaml')
        for name, value in {'topic': '/vlp/position', 'history_seconds': 60.0,
                            'max_points': 10000, 'frame_id': 'map',
                            'config_file': config}.items():
            self.declare_parameter(name, value)
        self.history = float(self.get_parameter('history_seconds').value)
        count = self.get_parameter('max_points').value
        if not np.isfinite(self.history) or self.history <= 0 or count < 2:
            raise ValueError('history_seconds must be positive; max_points must be >= 2')
        self.points = deque(maxlen=count)
        self.frame = self.get_parameter('frame_id').value
        self.topic = self.get_parameter('topic').value
        self.last_received = None
        self.last_stamp = None
        self.last_point = None
        self.frame_warning = None
        with open(self.get_parameter('config_file').value, encoding='utf-8') as stream:
            leds = np.asarray(yaml.safe_load(stream)['LED'], dtype=float)
        if leds.ndim != 2 or leds.shape[1] != 3 or not np.isfinite(leds).all():
            raise ValueError('LED configuration must contain finite XYZ coordinates')
        self.leds = leds
        self.fig, self.ax = plt.subplots(figsize=(8, 7))
        self.fig.canvas.manager.set_window_title('VLP trajectory')
        self.fig.subplots_adjust(bottom=0.16)
        self.ax.scatter(leds[:, 0], leds[:, 1], marker='x', color='black', label='LEDs')
        for i, (x, y, _) in enumerate(leds):
            self.ax.annotate(f'LED {i + 1}', (x, y), xytext=(5, 5), textcoords='offset points')
        self.line, = self.ax.plot([], [], '-', color='tab:blue', linewidth=1.5, label='Trajectory')
        self.current, = self.ax.plot([], [], 'o', color='tab:red', markersize=7, label='Latest')
        self.status = self.fig.text(0.12, 0.04, f'Waiting for {self.topic} ...', fontsize=10)
        self.ax.set(xlabel='X (m)', ylabel='Y (m)',
                    title=f'VLP trajectory — last {self.history:g} s | frame: {self.frame}')
        self.ax.set_aspect('equal', adjustable='box')
        self.ax.grid(True, alpha=0.3)
        self.ax.legend(loc='upper right')
        self.fig.canvas.mpl_connect('key_press_event', self.on_key)
        self.subscription = self.create_subscription(
            PointStamped, self.topic, self.on_position, qos_profile_sensor_data)
        self.get_logger().info(f'Listening to {self.topic}; press C to clear, close window to exit')
        self.refresh()

    def on_key(self, event):
        if event.key in ('c', 'C'):
            self.points.clear()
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
        # Avoid joining unrelated segments after a publisher restart or long gap.
        now = time.monotonic()
        if ((self.last_stamp is not None and stamp < self.last_stamp) or
                (self.last_received is not None and now - self.last_received > 2.0)):
            self.points.clear()
        self.last_stamp = stamp
        self.last_received = now
        self.last_point = xyz
        self.frame_warning = None
        self.points.append((now, *xyz))

    def refresh(self):
        now = time.monotonic()
        while self.points and now - self.points[0][0] > self.history:
            self.points.popleft()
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
        self.fig.canvas.draw_idle()


def main():
    rclpy.init()
    node = None
    try:
        if 'agg' == plt.get_backend().lower():
            raise RuntimeError('No interactive Matplotlib backend. Run in a desktop terminal with DISPLAY set.')
        node = TrajectoryPlotter()
        plt.show(block=False)
        while rclpy.ok() and plt.fignum_exists(node.fig.number):
            # Service multiple queued messages, with a bounded GUI update delay.
            for _ in range(10):
                rclpy.spin_once(node, timeout_sec=0.0)
            node.refresh()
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
