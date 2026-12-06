#!/usr/bin/env python3
"""Converte LaserScan em PointCloud2 (Atividade 4).

O Gazebo publica /scan (LaserScan). Este no gera /scan/points (PointCloud2)
para visualizar o Lidar 2D como nuvem de pontos no RViz.
"""

import math
import struct

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2, PointField


class ScanToPoints(Node):

    def __init__(self):
        super().__init__('scan_to_points')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('points_topic', '/scan/points')
        self.scan_topic = self.get_parameter('scan_topic').value
        self.points_topic = self.get_parameter('points_topic').value

        self.pub = self.create_publisher(PointCloud2, self.points_topic, 10)
        self.create_subscription(LaserScan, self.scan_topic, self.callback, 10)
        self.get_logger().info(
            f'LaserScan {self.scan_topic} -> PointCloud2 {self.points_topic}')

    def callback(self, scan):
        points = []
        angle = scan.angle_min
        for r in scan.ranges:
            if math.isfinite(r) and scan.range_min < r < scan.range_max:
                points.append((r * math.cos(angle),
                               r * math.sin(angle),
                               0.0))
            angle += scan.angle_increment

        cloud = PointCloud2()
        cloud.header = scan.header
        cloud.height = 1
        cloud.width = len(points)
        cloud.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = 12 * len(points)
        cloud.is_dense = True
        cloud.data = b''.join(struct.pack('<fff', *p) for p in points)
        self.pub.publish(cloud)


def main(args=None):
    rclpy.init(args=args)
    node = ScanToPoints()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
