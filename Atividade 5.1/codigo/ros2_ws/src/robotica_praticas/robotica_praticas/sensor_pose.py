#!/usr/bin/env python3
"""Fusao simples para a Atividade 4.

x, y e velocidades vem da odometria das rodas; o yaw vem da IMU.
O resultado e publicado em /odometry/sensor_fused e /sensor_pose, para ser
usado pelo no figure8 no lugar do ground truth.
"""

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu

from .geometry import normalize_angle, quaternion_from_euler, quaternion_to_yaw


class SensorPose(Node):

    def __init__(self):
        super().__init__('sensor_pose')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('output_topic', '/odometry/sensor_fused')
        self.declare_parameter('pose_topic', '/sensor_pose')
        self.declare_parameter('publish_rate', 30.0)
        self.declare_parameter('use_imu_yaw', True)
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('child_frame_id', 'base_footprint')

        self.odom_topic = self.get_parameter('odom_topic').value
        self.imu_topic = self.get_parameter('imu_topic').value
        self.output_topic = self.get_parameter('output_topic').value
        self.pose_topic = self.get_parameter('pose_topic').value
        self.rate = float(self.get_parameter('publish_rate').value)
        self.use_imu_yaw = bool(self.get_parameter('use_imu_yaw').value)
        self.frame_id = self.get_parameter('frame_id').value
        self.child_frame_id = self.get_parameter('child_frame_id').value

        self.odom = None
        self.odom_yaw = 0.0
        self.imu_yaw = None
        self.yaw_offset = None

        self.pub = self.create_publisher(Odometry, self.output_topic, 10)
        self.pub_pose = self.create_publisher(PoseStamped, self.pose_topic, 10)
        self.create_subscription(Odometry, self.odom_topic, self.odom_cb, 20)
        self.create_subscription(Imu, self.imu_topic, self.imu_cb, 20)
        self.create_timer(1.0 / self.rate, self.publish)

        self.get_logger().info(
            f'Fusao sensor: odom={self.odom_topic} imu={self.imu_topic} '
            f'-> {self.output_topic}')

    def odom_cb(self, msg):
        self.odom = msg
        self.odom_yaw = quaternion_to_yaw(
            msg.pose.pose.orientation.x,
            msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z,
            msg.pose.pose.orientation.w)

    def imu_cb(self, msg):
        self.imu_yaw = quaternion_to_yaw(
            msg.orientation.x, msg.orientation.y,
            msg.orientation.z, msg.orientation.w)
        if self.yaw_offset is None and self.odom is not None:
            self.yaw_offset = normalize_angle(self.imu_yaw - self.odom_yaw)

    def publish(self):
        if self.odom is None:
            return
        yaw = self.odom_yaw
        if self.use_imu_yaw and self.imu_yaw is not None:
            if self.yaw_offset is None:
                self.yaw_offset = normalize_angle(self.imu_yaw - self.odom_yaw)
            yaw = normalize_angle(self.imu_yaw - self.yaw_offset)

        x = self.odom.pose.pose.position.x
        y = self.odom.pose.pose.position.y
        q = quaternion_from_euler(0.0, 0.0, yaw)
        stamp = self.get_clock().now().to_msg()

        out = Odometry()
        out.header.stamp = stamp
        out.header.frame_id = self.frame_id
        out.child_frame_id = self.child_frame_id
        out.pose.pose.position.x = x
        out.pose.pose.position.y = y
        out.pose.pose.position.z = 0.0
        out.pose.pose.orientation.x = q[0]
        out.pose.pose.orientation.y = q[1]
        out.pose.pose.orientation.z = q[2]
        out.pose.pose.orientation.w = q[3]
        out.twist = self.odom.twist
        out.pose.covariance = self.odom.pose.covariance
        out.twist.covariance = self.odom.twist.covariance
        self.pub.publish(out)

        pose = PoseStamped()
        pose.header = out.header
        pose.pose = out.pose.pose
        self.pub_pose.publish(pose)


def main(args=None):
    rclpy.init(args=args)
    node = SensorPose()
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
