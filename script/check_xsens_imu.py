#!/usr/bin/env python3
"""Observe actual ROS IMU messages for ten seconds and report their validity."""
import json
import math
import statistics
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

rclpy.init()
node = rclpy.create_node("check_xsens_imu")
samples = []


def receive(msg):
    samples.append((time.monotonic(), time.time(), msg))


subscription = node.create_subscription(Imu, "/imu/data", receive, qos_profile_sensor_data)
deadline = time.monotonic() + 12.0
while time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.1)

report = {"topic": "/imu/data", "messages": len(samples)}
if len(samples) > 1:
    stamps = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, _, m in samples]
    intervals = [b - a for a, b in zip(stamps, stamps[1:])]
    acceleration = [math.sqrt(sum(v * v for v in (m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))) for _, _, m in samples]
    angular_velocity = [math.sqrt(sum(v * v for v in (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z))) for _, _, m in samples]
    missing = sum(int(m.linear_acceleration_covariance[0] == -1 or m.angular_velocity_covariance[0] == -1) for _, _, m in samples)
    last = samples[-1][2]
    report.update(
        frame_ids=sorted(set(m.header.frame_id for _, _, m in samples)),
        received_hz=(len(samples) - 1) / (samples[-1][0] - samples[0][0]),
        stamp_hz=(len(samples) - 1) / (stamps[-1] - stamps[0]) if stamps[-1] > stamps[0] else None,
        stamp_interval_min_s=min(intervals),
        stamp_interval_max_s=max(intervals),
        non_increasing_stamps=sum(dt <= 0 for dt in intervals),
        missing_accel_or_gyro_messages=missing,
        mean_acceleration_norm_m_s2=statistics.mean(acceleration),
        mean_angular_velocity_norm_rad_s=statistics.mean(angular_velocity),
        mean_host_minus_stamp_s=statistics.mean(wall - stamp for (_, wall, _), stamp in zip(samples, stamps)),
        all_motion_values_finite=all(math.isfinite(x) for x in acceleration + angular_velocity),
        last_acceleration_m_s2=[last.linear_acceleration.x, last.linear_acceleration.y, last.linear_acceleration.z],
        last_angular_velocity_rad_s=[last.angular_velocity.x, last.angular_velocity.y, last.angular_velocity.z],
    )
print(json.dumps(report, indent=2))
node.destroy_node()
rclpy.shutdown()
raise SystemExit(0 if len(samples) > 1 and report["missing_accel_or_gyro_messages"] == 0 and report["non_increasing_stamps"] == 0 and report["all_motion_values_finite"] else 1)
