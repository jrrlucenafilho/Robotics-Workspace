#!/usr/bin/env python3
"""Converte NavSatFix (lat, lon, alt) em coordenadas locais X,Y,Z.

Atividade 4: o GPS do Gazebo publica /gps/fix e este no publica /gps/xyz
(geometry_msgs/PointStamped) usando uma projecao equiretangular local.
"""

import math

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix

EARTH_RADIUS = 6378137.0


class GpsToXyz(Node):

    def __init__(self):
        super().__init__('gps_to_xyz')
        self.declare_parameter('gps_topic', '/gps/fix')
        self.declare_parameter('xyz_topic', '/gps/xyz')
        self.declare_parameter('datum_lat', 0.0)
        self.declare_parameter('datum_lon', 0.0)
        self.declare_parameter('datum_alt', 0.0)
        self.declare_parameter('frame_id', 'map')

        self.gps_topic = self.get_parameter('gps_topic').value
        self.xyz_topic = self.get_parameter('xyz_topic').value
        self.lat0 = math.radians(float(self.get_parameter('datum_lat').value))
        self.lon0 = math.radians(float(self.get_parameter('datum_lon').value))
        self.alt0 = float(self.get_parameter('datum_alt').value)
        self.frame_id = self.get_parameter('frame_id').value

        self.pub = self.create_publisher(PointStamped, self.xyz_topic, 10)
        self.create_subscription(NavSatFix, self.gps_topic, self.callback, 10)
        self.get_logger().info(
            f'GPS {self.gps_topic} -> {self.xyz_topic} | datum='
            f'({math.degrees(self.lat0):.6f}, '
            f'{math.degrees(self.lon0):.6f})')

    def callback(self, msg):
        if math.isnan(msg.latitude) or math.isnan(msg.longitude):
            return
        lat = math.radians(msg.latitude)
        lon = math.radians(msg.longitude)
        x = (lon - self.lon0) * EARTH_RADIUS * math.cos(self.lat0)
        y = (lat - self.lat0) * EARTH_RADIUS
        z = msg.altitude - self.alt0

        out = PointStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.frame_id
        out.point.x = x
        out.point.y = y
        out.point.z = z
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = GpsToXyz()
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
