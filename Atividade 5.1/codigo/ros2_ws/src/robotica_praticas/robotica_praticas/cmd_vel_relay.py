#!/usr/bin/env python3
"""Relay de /cmd_vel para o topico nao-estampado do diff_drive_controller.

O diff_drive_controller (ros2_control) assina ~/cmd_vel_unstamped.
Para manter a interface padrao /cmd_vel usada nos roteiros, este no faz a
ponte entre os dois topicos.
"""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class CmdVelRelay(Node):

    def __init__(self):
        super().__init__('cmd_vel_relay')
        self.declare_parameter('input_topic', '/cmd_vel')
        self.declare_parameter(
            'output_topic', '/diff_drive_controller/cmd_vel_unstamped')
        self.input_topic = self.get_parameter('input_topic').value
        self.output_topic = self.get_parameter('output_topic').value

        self.pub = self.create_publisher(Twist, self.output_topic, 10)
        self.create_subscription(Twist, self.input_topic, self.callback, 10)
        self.get_logger().info(
            f'Relay Twist: {self.input_topic} -> {self.output_topic}')

    def callback(self, msg):
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelRelay()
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
