#!/usr/bin/env python3
"""Monitor online FAST-LIO rates and timestamp ages without decoding cloud points."""

import argparse
from collections import deque
import math
import statistics
import struct
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


def header_stamp_ns(data):
    """Read the leading std_msgs/Header stamp from ROS 2 Humble CDR bytes."""
    if len(data) < 12:
        raise ValueError('消息长度不足，无法读取 Header')
    representation = int.from_bytes(data[:2], 'big')
    if representation not in (0, 1):
        raise ValueError(f'不支持的 CDR 编码：{representation}')
    endian = '<' if representation == 1 else '>'
    sec, nsec = struct.unpack_from(endian + 'iI', data, 4)
    if nsec >= 1_000_000_000:
        raise ValueError('Header 纳秒字段无效')
    return sec * 1_000_000_000 + nsec


class Monitor(Node):
    def __init__(self, window):
        super().__init__('fastlio_rate_age_monitor')
        self.window = window
        self.topics = ('/livox/lidar', '/imu/data', '/Odometry')
        self.samples = {topic: deque() for topic in self.topics}
        self.counts = dict.fromkeys(self.topics, 0)
        self.previous_counts = dict(self.counts)
        self.last_receive = dict.fromkeys(self.topics)
        self.errors = dict.fromkeys(self.topics, 0)
        self.previous_report = time.monotonic()
        self.subscriptions_kept = []
        for topic, msg_type in zip(self.topics, (CustomMsg, Imu, Odometry)):
            self.subscriptions_kept.append(self.create_subscription(
                msg_type, topic,
                lambda data, topic=topic: self.receive(topic, data),
                qos_profile_sensor_data, raw=True))

    def trim(self, topic, now):
        samples = self.samples[topic]
        while samples and samples[0][0] < now - self.window:
            samples.popleft()

    def receive(self, topic, data):
        # Capture wall time immediately; do not deserialize the point sequence.
        received_ns = time.time_ns()
        now = time.monotonic()
        try:
            stamp_ns = header_stamp_ns(data)
        except ValueError as exc:
            self.errors[topic] += 1
            if self.errors[topic] == 1:
                self.get_logger().error(f'{topic}: {exc}')
            return
        self.counts[topic] += 1
        self.last_receive[topic] = now
        self.samples[topic].append((now, (received_ns - stamp_ns) / 1_000_000))
        self.trim(topic, now)

    def report(self, now):
        elapsed = now - self.previous_report
        print('\n话题                 接收Hz    age均值ms   ageP95ms    age最大ms   静默s   总接收数', flush=True)
        for topic in self.topics:
            self.trim(topic, now)
            rate = (self.counts[topic] - self.previous_counts[topic]) / elapsed
            ages = sorted(sample[1] for sample in self.samples[topic])
            if not ages:
                print(f'{topic:<20} {rate:7.2f}    最近窗口没有有效消息；'
                      f'总接收={self.counts[topic]}，解析错误={self.errors[topic]}', flush=True)
                continue
            p95 = ages[math.ceil(0.95 * len(ages)) - 1]
            quiet = now - self.last_receive[topic]
            print(f'{topic:<20} {rate:7.2f} {statistics.fmean(ages):12.1f}'
                  f' {p95:10.1f} {ages[-1]:12.1f} {quiet:7.2f} {self.counts[topic]:10d}', flush=True)
        self.previous_counts = dict(self.counts)
        self.previous_report = now


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=60, help='监测秒数，默认 60；0 表示直到 Ctrl+C')
    parser.add_argument('--interval', type=float, default=2, help='输出间隔秒数，默认 2')
    parser.add_argument('--window', type=float, default=10, help='age 统计最近多少秒，默认 10')
    args = parser.parse_args()
    for name in ('duration', 'interval', 'window'):
        value = getattr(args, name)
        if not math.isfinite(value) or value < 0 or (name != 'duration' and value == 0):
            parser.error(f'--{name} 数值无效')

    rclpy.init()
    monitor = None
    try:
        monitor = Monitor(args.window)
        print('轻量在线监测：raw=True，只读取 Header，不转换点云中的每个点。', flush=True)
        print('age = 本机系统时间 - 消息时间戳，包含时钟偏移；单位 ms。', flush=True)
        print('雷达 Header 是帧开始，里程计是帧末；age 差值不等于算法耗时。', flush=True)
        print('接收Hz按输出间隔计算；启动时发现节点可能需要几秒。Ctrl+C 只停止监测。', flush=True)
        started = time.monotonic()
        while rclpy.ok():
            now = time.monotonic()
            if args.duration and now - started >= args.duration:
                break
            if now - monitor.previous_report >= args.interval:
                monitor.report(now)
            rclpy.spin_once(monitor, timeout_sec=0.1)
        if rclpy.ok() and time.monotonic() - monitor.previous_report > 0.5:
            monitor.report(time.monotonic())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if monitor is not None:
            monitor.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
