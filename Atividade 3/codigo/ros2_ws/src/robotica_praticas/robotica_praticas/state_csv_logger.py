#!/usr/bin/env python3
"""Grava os estados da Atividade 5.1 em CSV para abrir no PlotJuggler.

Colunas:
    t
    gt_x, gt_y, gt_yaw                 (ground truth do Gazebo)
    raw_x, raw_y, raw_yaw              (odometria bruta usada pelo EKF)
    ekf_x, ekf_y, ekf_yaw              (/odometry/filtered)
    des_x, des_y, des_yaw              (/figure8/desired)

Uso:
    ros2 run plotjuggler plotjuggler -d /tmp/atividade5_1_estados.csv
"""

import csv
import math
import os

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from .geometry import quaternion_to_yaw


class StateCsvLogger(Node):

    def __init__(self):
        super().__init__('state_csv')
        self.declare_parameter('groundtruth_topic', '/groundtruth/odom')
        self.declare_parameter('raw_topic', '/diff_drive_controller/odom')
        self.declare_parameter('filtered_topic', '/odometry/filtered')
        self.declare_parameter('desired_topic', '/figure8/desired')
        self.declare_parameter('csv_path', '/tmp/atividade5_1_estados.csv')
        self.declare_parameter('rate', 30.0)

        self.csv_path = self.get_parameter('csv_path').value
        rate = float(self.get_parameter('rate').value)
        os.makedirs(os.path.dirname(os.path.abspath(self.csv_path)),
                    exist_ok=True)
        self.file = open(self.csv_path, 'w', newline='', encoding='utf-8')
        self.writer = csv.writer(self.file)
        self.writer.writerow([
            't',
            'gt_x', 'gt_y', 'gt_yaw',
            'raw_x', 'raw_y', 'raw_yaw',
            'ekf_x', 'ekf_y', 'ekf_yaw',
            'des_x', 'des_y', 'des_yaw',
        ])
        nan = math.nan
        self.gt = (nan, nan, nan)
        self.raw = (nan, nan, nan)
        self.ekf = (nan, nan, nan)
        self.des = (nan, nan, nan)
        self.rows = 0

        self.create_subscription(
            Odometry, self.get_parameter('groundtruth_topic').value,
            self.gt_cb, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, self.get_parameter('raw_topic').value,
            self.raw_cb, 20)
        self.create_subscription(
            Odometry, self.get_parameter('filtered_topic').value,
            self.ekf_cb, 20)
        self.create_subscription(
            PoseStamped, self.get_parameter('desired_topic').value,
            self.des_cb, 20)
        self.create_timer(1.0 / rate, self.write_row)
        self.get_logger().info(f'CSV de estados: {self.csv_path}')

    @staticmethod
    def pose_to_xyz(msg):
        return (msg.pose.pose.position.x,
                msg.pose.pose.position.y,
                quaternion_to_yaw(msg.pose.pose.orientation.x,
                                  msg.pose.pose.orientation.y,
                                  msg.pose.pose.orientation.z,
                                  msg.pose.pose.orientation.w))

    def gt_cb(self, msg):
        self.gt = self.pose_to_xyz(msg)

    def raw_cb(self, msg):
        self.raw = self.pose_to_xyz(msg)

    def ekf_cb(self, msg):
        self.ekf = self.pose_to_xyz(msg)

    def des_cb(self, msg):
        self.des = (msg.pose.position.x,
                    msg.pose.position.y,
                    quaternion_to_yaw(msg.pose.orientation.x,
                                      msg.pose.orientation.y,
                                      msg.pose.orientation.z,
                                      msg.pose.orientation.w))

    def write_row(self):
        # Só grava quando groundtruth, bruta, EKF e desejada já existem.
        # Linhas com "nan" fazem o PlotJuggler tratar a coluna como string
        # e impedir o arrasto para o gráfico.
        values = self.gt + self.raw + self.ekf + self.des
        if any(math.isnan(v) for v in values):
            return
        t = self.get_clock().now().nanoseconds * 1e-9
        self.writer.writerow([
            f'{t:.6f}',
            *[f'{v:.6f}' for v in self.gt],
            *[f'{v:.6f}' for v in self.raw],
            *[f'{v:.6f}' for v in self.ekf],
            *[f'{v:.6f}' for v in self.des],
        ])
        self.rows += 1
        if self.rows % 30 == 0:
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
    node = StateCsvLogger()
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
