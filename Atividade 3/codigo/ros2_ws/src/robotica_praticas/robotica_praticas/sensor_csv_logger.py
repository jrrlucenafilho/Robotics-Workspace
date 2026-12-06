#!/usr/bin/env python3
"""Grava IMU, GPS e GPS convertido em CSV para abrir no PlotJuggler.

O Atividade 4 launch sobe este nó por padrão. O arquivo gerado pode ser
aberto com:
    ros2 run plotjuggler plotjuggler -d /tmp/atividade4_sensores.csv
"""

import csv
import math
import os

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix


class SensorCsvLogger(Node):

    def __init__(self):
        super().__init__('sensor_csv')
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('gps_topic', '/gps/fix')
        self.declare_parameter('gps_xyz_topic', '/gps/xyz')
        self.declare_parameter('csv_path', '/tmp/atividade4_sensores.csv')

        self.imu_topic = self.get_parameter('imu_topic').value
        self.gps_topic = self.get_parameter('gps_topic').value
        self.gps_xyz_topic = self.get_parameter('gps_xyz_topic').value
        self.csv_path = self.get_parameter('csv_path').value

        os.makedirs(os.path.dirname(os.path.abspath(self.csv_path)),
                    exist_ok=True)
        self.file = open(self.csv_path, 'w', newline='', encoding='utf-8')
        self.writer = csv.writer(self.file)
        self.writer.writerow([
            't',
            'orientation_x', 'orientation_y', 'orientation_z', 'orientation_w',
            'angular_x', 'angular_y', 'angular_z',
            'linear_x', 'linear_y', 'linear_z',
            'gps_lat', 'gps_lon', 'gps_alt',
            'gps_x', 'gps_y', 'gps_z',
        ])
        self.gps = (math.nan, math.nan, math.nan)
        self.gps_xyz = (math.nan, math.nan, math.nan)
        self.rows = 0

        self.create_subscription(Imu, self.imu_topic, self.imu_cb, 20)
        self.create_subscription(NavSatFix, self.gps_topic, self.gps_cb, 20)
        self.create_subscription(PointStamped, self.gps_xyz_topic,
                                 self.gps_xyz_cb, 20)
        self.get_logger().info(f'CSV de sensores: {self.csv_path}')

    def gps_cb(self, msg):
        self.gps = (msg.latitude, msg.longitude, msg.altitude)

    def gps_xyz_cb(self, msg):
        self.gps_xyz = (msg.point.x, msg.point.y, msg.point.z)

    def imu_cb(self, msg):
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        q = msg.orientation
        av = msg.angular_velocity
        la = msg.linear_acceleration
        lat, lon, alt = self.gps
        gx, gy, gz = self.gps_xyz
        self.writer.writerow([
            f'{t:.6f}',
            f'{q.x:.6f}', f'{q.y:.6f}', f'{q.z:.6f}', f'{q.w:.6f}',
            f'{av.x:.6f}', f'{av.y:.6f}', f'{av.z:.6f}',
            f'{la.x:.6f}', f'{la.y:.6f}', f'{la.z:.6f}',
            f'{lat:.8f}', f'{lon:.8f}', f'{alt:.6f}',
            f'{gx:.6f}', f'{gy:.6f}', f'{gz:.6f}',
        ])
        self.rows += 1
        if self.rows % 50 == 0:
            self.file.flush()

    def destroy_node(self):
        try:
            self.file.flush()
            self.file.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SensorCsvLogger()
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
