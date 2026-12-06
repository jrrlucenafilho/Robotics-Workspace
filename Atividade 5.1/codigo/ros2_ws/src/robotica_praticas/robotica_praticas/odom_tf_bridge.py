#!/usr/bin/env python3
"""Ponte de odometria + TF com ruido opcional (Atividade 5.2).

O diff_drive_controller esta configurado com enable_odom_tf=false. Este no
publica a TF odom -> base_footprint e, opcionalmente, adiciona ruido na
odometria (random walk proporcional ao deslocamento) para comparar SLAM.

Entrada padrao: /odom (encoder). Pode-se usar /groundtruth/odom para o caso
"sem ruido".
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_srvs.srv import Empty
from tf2_ros import TransformBroadcaster

from .geometry import normalize_angle, quaternion_from_euler, quaternion_to_yaw


class OdomTfBridge(Node):

    def __init__(self):
        super().__init__('odom_tf_bridge')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('output_topic', '/odom_used')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('publish_odom', True)
        self.declare_parameter('noise_enabled', False)
        self.declare_parameter('noise_xy_per_m', 0.03)
        self.declare_parameter('noise_yaw_per_rad', 0.03)
        self.declare_parameter('bias_xy_per_m', 0.0)
        self.declare_parameter('bias_yaw_per_rad', 0.0)

        self.odom_topic = self.get_parameter('odom_topic').value
        self.output_topic = self.get_parameter('output_topic').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        self.publish_odom = bool(self.get_parameter('publish_odom').value)
        self.noise_enabled = bool(
            self.get_parameter('noise_enabled').value)
        self.noise_xy_per_m = float(
            self.get_parameter('noise_xy_per_m').value)
        self.noise_yaw_per_rad = float(
            self.get_parameter('noise_yaw_per_rad').value)
        self.bias_xy_per_m = float(
            self.get_parameter('bias_xy_per_m').value)
        self.bias_yaw_per_rad = float(
            self.get_parameter('bias_yaw_per_rad').value)

        self.pub = self.create_publisher(Odometry, self.output_topic, 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Odometry, self.odom_topic, self.callback, 20)
        self.create_service(Empty, '~/reset', self.reset_callback)

        self.last_raw = None
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_stamp = self.get_clock().now().to_msg()

        self.get_logger().info(
            f'Odometria: {self.odom_topic} -> {self.output_topic} | '
            f'TF={self.publish_tf} | ruido={self.noise_enabled}')

    def reset_callback(self, request, response):
        self.last_raw = None
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.get_logger().info('Odometria resetada para zero.')
        return response

    def callback(self, msg):
        raw = (msg.pose.pose.position.x,
               msg.pose.pose.position.y,
               quaternion_to_yaw(msg.pose.pose.orientation.x,
                                 msg.pose.pose.orientation.y,
                                 msg.pose.pose.orientation.z,
                                 msg.pose.pose.orientation.w))

        if not self.noise_enabled:
            x, y, yaw = raw
        else:
            if self.last_raw is None:
                self.x, self.y, self.yaw = raw
            else:
                dx = raw[0] - self.last_raw[0]
                dy = raw[1] - self.last_raw[1]
                dyaw = normalize_angle(raw[2] - self.last_raw[2])
                distance = math.hypot(dx, dy)

                sigma_xy = self.noise_xy_per_m * distance
                sigma_yaw = self.noise_yaw_per_rad * abs(dyaw)
                bias_x = self.bias_xy_per_m * dx
                bias_y = self.bias_xy_per_m * dy
                bias_yaw = self.bias_yaw_per_rad * dyaw

                dx += bias_x + (self.get_random() * sigma_xy
                                if sigma_xy > 0.0 else 0.0)
                dy += bias_y + (self.get_random() * sigma_xy
                                if sigma_xy > 0.0 else 0.0)
                dyaw += bias_yaw + (self.get_random() * sigma_yaw
                                    if sigma_yaw > 0.0 else 0.0)

                self.x += dx
                self.y += dy
                self.yaw = normalize_angle(self.yaw + dyaw)
            x, y, yaw = self.x, self.y, self.yaw
        self.last_raw = raw

        q = quaternion_from_euler(0.0, 0.0, yaw)
        stamp = msg.header.stamp

        out = Odometry()
        out.header.stamp = stamp
        out.header.frame_id = self.odom_frame
        out.child_frame_id = self.base_frame
        out.pose.pose.position.x = x
        out.pose.pose.position.y = y
        out.pose.pose.position.z = 0.0
        out.pose.pose.orientation.x = q[0]
        out.pose.pose.orientation.y = q[1]
        out.pose.pose.orientation.z = q[2]
        out.pose.pose.orientation.w = q[3]
        out.twist.twist = msg.twist.twist
        out.pose.covariance = [
            0.0025, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0025, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.01, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.01, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.01, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.01,
        ]
        out.twist.covariance = msg.twist.covariance
        if self.publish_odom:
            self.pub.publish(out)

        if self.publish_tf:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.odom_frame
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x = x
            tf.transform.translation.y = y
            tf.transform.translation.z = 0.0
            tf.transform.rotation.x = q[0]
            tf.transform.rotation.y = q[1]
            tf.transform.rotation.z = q[2]
            tf.transform.rotation.w = q[3]
            self.tf_broadcaster.sendTransform(tf)

    @staticmethod
    def get_random():
        # random.gauss(0, 1) sem importar random no topo para deixar claro
        import random
        return random.gauss(0.0, 1.0)


def main(args=None):
    rclpy.init(args=args)
    node = OdomTfBridge()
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
