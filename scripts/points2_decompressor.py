#!/usr/bin/env python3
# Decompresses k4a/points2/compressed (zlib) into a standard PointCloud2,
# consumable by rviz / PCL / open3d without custom code.
#
# Usage:
#   ros2 run azure_kinect_ros2_driver points2_decompressor.py
#   ros2 run azure_kinect_ros2_driver points2_decompressor.py \
#       --ros-args -p input_topic:=k4a/points2/compressed \
#                  -p output_topic:=k4a/points2_decoded
import sys
import zlib

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from azure_kinect_ros2_driver.msg import K4aPointCloudCompressed
from sensor_msgs.msg import PointCloud2, PointField


def parse_fields(layout):
    """'x:7@0,y:7@4,z:7@8,rgb:7@12' -> [PointField]."""
    fields = []
    for item in layout.split(','):
        if not item:
            continue
        name, rest = item.split(':')
        datatype, offset = rest.split('@')
        f = PointField()
        f.name = name
        f.datatype = int(datatype)
        f.offset = int(offset)
        f.count = 1
        fields.append(f)
    return fields


class Points2Decompressor(Node):
    def __init__(self):
        super().__init__('points2_decompressor')
        self.declare_parameter('input_topic', 'k4a/points2/compressed')
        self.declare_parameter('output_topic', 'k4a/points2_decoded')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        in_topic = self.get_parameter('input_topic').value
        out_topic = self.get_parameter('output_topic').value
        self.pub_ = self.create_publisher(PointCloud2, out_topic, qos)
        self.sub_ = self.create_subscription(
            K4aPointCloudCompressed, in_topic, self.cb, qos)
        self.get_logger().info(
            f'{in_topic} --zlib--> {out_topic}')

    def cb(self, msg):
        if msg.compression != 'zlib':
            self.get_logger().warn(
                f'unsupported compression "{msg.compression}", message skipped')
            return
        try:
            raw = zlib.decompress(msg.data)
        except zlib.error as exc:
            self.get_logger().warn(f'zlib.decompress() failed: {exc}')
            return
        if len(raw) != msg.original_size:
            self.get_logger().warn(
                f'decompressed size {len(raw)} != expected {msg.original_size}')
        out = PointCloud2()
        out.header = msg.header
        out.height = msg.height
        out.width = msg.width
        out.fields = parse_fields(msg.fields)
        out.is_dense = msg.is_dense
        out.is_bigendian = False
        out.point_step = msg.point_step
        out.row_step = msg.row_step
        out.data = raw
        self.pub_.publish(out)


def main():
    rclpy.init()
    node = Points2Decompressor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
