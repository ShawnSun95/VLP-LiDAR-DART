#!/usr/bin/env python3
"""Publish a visualization PointCloud2 from Livox CustomMsg without changing the bag."""
import struct

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from livox_ros_driver2.msg import CustomMsg
from sensor_msgs.msg import PointCloud2, PointField


POINT = struct.Struct('<ffffBB2xI')
FIELDS = [
    PointField(name=name, offset=offset, datatype=datatype, count=1)
    for name, offset, datatype in (
        ('x', 0, PointField.FLOAT32), ('y', 4, PointField.FLOAT32),
        ('z', 8, PointField.FLOAT32), ('intensity', 12, PointField.FLOAT32),
        ('tag', 16, PointField.UINT8), ('line', 17, PointField.UINT8),
        ('offset_time', 20, PointField.UINT32),
    )
]


def convert(message):
    data = bytearray(POINT.size * len(message.points))
    for index, point in enumerate(message.points):
        POINT.pack_into(data, index * POINT.size, point.x, point.y, point.z,
                        float(point.reflectivity), point.tag, point.line, point.offset_time)
    return PointCloud2(
        header=message.header, height=1, width=len(message.points), fields=FIELDS,
        is_bigendian=False, point_step=POINT.size, row_step=len(data),
        data=bytes(data), is_dense=False,
    )


class LivoxToPointCloud2(Node):
    def __init__(self):
        super().__init__('livox_to_pointcloud2')
        self.publisher = self.create_publisher(PointCloud2, '/livox/points', qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            CustomMsg, '/livox/lidar', self.receive, qos_profile_sensor_data)
        self.received_first = False
        self.get_logger().info('等待 /livox/lidar (CustomMsg)，输出 /livox/points (PointCloud2)')

    def receive(self, message):
        self.publisher.publish(convert(message))
        if not self.received_first:
            self.get_logger().info(
                f'已转换首帧：{len(message.points)} 点，frame_id={message.header.frame_id}')
            self.received_first = True


def main():
    rclpy.init()
    node = LivoxToPointCloud2()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
