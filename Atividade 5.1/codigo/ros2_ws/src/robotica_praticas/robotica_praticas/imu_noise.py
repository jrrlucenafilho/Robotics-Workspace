#!/usr/bin/env python3
"""Republisher de IMU com ruido adicional de orientacao.

O plugin do Gazebo ja adiciona ruido em velocidade angular e aceleracao.
A orientacao do plugin e exata (vem da pose do link), entao este no adiciona
ruido gaussiano na orientacao para cumprir o requisito da Atividade 4.

Topico de entrada:  /imu/data_raw
Topico de saida:    /imu/data
"""

import math
import random

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

from .geometry import quaternion_from_euler, quaternion_to_euler


class ImuNoise(Node):

    def __init__(self):
        super().__init__('imu_noise')
        self.declare_parameter('input_topic', '/imu/data_raw')
        self.declare_parameter('output_topic', '/imu/data')
        self.declare_parameter('orientation_stddev', 0.005)
        self.declare_parameter('angular_velocity_stddev', 0.0)
        self.declare_parameter('linear_acceleration_stddev', 0.0)
        self.declare_parameter('frame_id', 'imu_link')

        self.input_topic = self.get_parameter('input_topic').value
        self.output_topic = self.get_parameter('output_topic').value
        self.ori_std = float(
            self.get_parameter('orientation_stddev').value)
        self.ang_std = float(
            self.get_parameter('angular_velocity_stddev').value)
        self.acc_std = float(
            self.get_parameter('linear_acceleration_stddev').value)
        self.frame_id = self.get_parameter('frame_id').value

        self.pub = self.create_publisher(Imu, self.output_topic, 20)
        self.create_subscription(Imu, self.input_topic, self.callback, 20)
        self.get_logger().info(
            f'IMU {self.input_topic} -> {self.output_topic} | '
            f'std_orientacao={self.ori_std}')

    def callback(self, msg):
        out = Imu()
        out.header = msg.header
        out.header.frame_id = self.frame_id

        roll, pitch, yaw = quaternion_to_euler(
            msg.orientation.x, msg.orientation.y,
            msg.orientation.z, msg.orientation.w)
        if self.ori_std > 0.0:
            roll += random.gauss(0.0, self.ori_std)
            pitch += random.gauss(0.0, self.ori_std)
            yaw += random.gauss(0.0, self.ori_std)
        q = quaternion_from_euler(roll, pitch, yaw)
        out.orientation.x = q[0]
        out.orientation.y = q[1]
        out.orientation.z = q[2]
        out.orientation.w = q[3]

        out.angular_velocity = msg.angular_velocity
        if self.ang_std > 0.0:
            out.angular_velocity.x += random.gauss(0.0, self.ang_std)
            out.angular_velocity.y += random.gauss(0.0, self.ang_std)
            out.angular_velocity.z += random.gauss(0.0, self.ang_std)

        out.linear_acceleration = msg.linear_acceleration
        if self.acc_std > 0.0:
            out.linear_acceleration.x += random.gauss(0.0, self.acc_std)
            out.linear_acceleration.y += random.gauss(0.0, self.acc_std)
            out.linear_acceleration.z += random.gauss(0.0, self.acc_std)

        var_o = self.ori_std ** 2 if self.ori_std > 0.0 else 1e-6
        var_w = self.ang_std ** 2 if self.ang_std > 0.0 else 1e-6
        var_a = self.acc_std ** 2 if self.acc_std > 0.0 else 1e-6
        out.orientation_covariance = [
            var_o, 0.0, 0.0,
            0.0, var_o, 0.0,
            0.0, 0.0, var_o]
        out.angular_velocity_covariance = [
            var_w, 0.0, 0.0,
            0.0, var_w, 0.0,
            0.0, 0.0, var_w]
        out.linear_acceleration_covariance = [
            var_a, 0.0, 0.0,
            0.0, var_a, 0.0,
            0.0, 0.0, var_a]

        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ImuNoise()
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
