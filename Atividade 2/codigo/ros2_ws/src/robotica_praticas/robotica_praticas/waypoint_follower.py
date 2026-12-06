#!/usr/bin/env python3
"""Seguimento de missao por waypoints (Atividade 3, exercicio 1.2).

Le os waypoints de um YAML e publica um objetivo por vez em /goal_pose.
Aguarda /pose_controller/reached antes de ir para o proximo.
"""

import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Bool, Int32

from .geometry import quaternion_from_euler


class WaypointFollower(Node):

    def __init__(self):
        super().__init__('waypoint_follower')
        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('reached_topic', '/pose_controller/reached')
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('start_delay', 3.0)
        self.declare_parameter('waypoint_timeout', 90.0)
        self.declare_parameter('loop', False)

        path = self.get_parameter('waypoints_file').value
        if not path:
            path = os.path.join(
                get_package_share_directory('robotica_praticas'),
                'config', 'waypoints.yaml')
        with open(path, 'r', encoding='utf-8') as stream:
            data = yaml.safe_load(stream)

        self.waypoints = data.get('waypoints', [])
        if not self.waypoints:
            raise RuntimeError(f'Nenhum waypoint encontrado em {path}')

        self.goal_topic = self.get_parameter('goal_topic').value
        self.reached_topic = self.get_parameter('reached_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.start_delay = float(self.get_parameter('start_delay').value)
        self.timeout = float(self.get_parameter('waypoint_timeout').value)
        self.loop = bool(self.get_parameter('loop').value)

        self.pub_goal = self.create_publisher(
            PoseStamped, self.goal_topic, 10)
        self.pub_index = self.create_publisher(
            Int32, '/waypoint_follower/index', 10)
        self.pub_done = self.create_publisher(
            Bool, '/waypoint_follower/done', 10)
        self.create_subscription(
            Bool, self.reached_topic, self.reached_callback, 10)

        self.index = -1
        self.waiting = False
        self.reached = False
        self.start_time = self.get_clock().now()
        self.goal_time = None
        self.finished = False
        self.timer = self.create_timer(0.1, self.step)

        self.get_logger().info(
            f'Missao com {len(self.waypoints)} waypoints | arquivo={path}')

    def reached_callback(self, msg):
        if self.waiting and msg.data:
            self.reached = True

    def send_next(self):
        self.index += 1
        if self.index >= len(self.waypoints):
            if self.loop:
                self.index = 0
            else:
                self.finished = True
                self.waiting = False
                self.pub_done.publish(Bool(data=True))
                self.get_logger().info('Missao concluida.')
                return

        wp = self.waypoints[self.index]
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.pose.position.x = float(wp['x'])
        msg.pose.position.y = float(wp['y'])
        theta = float(wp.get('theta', 0.0))
        q = quaternion_from_euler(0.0, 0.0, theta)
        msg.pose.orientation.x = q[0]
        msg.pose.orientation.y = q[1]
        msg.pose.orientation.z = q[2]
        msg.pose.orientation.w = q[3]

        self.waiting = True
        self.reached = False
        self.goal_time = self.get_clock().now()
        self.pub_goal.publish(msg)
        self.pub_index.publish(Int32(data=self.index))
        name = wp.get('name', f'WP{self.index}')
        self.get_logger().info(
            f'Waypoint {self.index + 1}/{len(self.waypoints)}: {name} '
            f'-> ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f})')

    def step(self):
        if self.finished:
            return

        now = self.get_clock().now()
        if self.index < 0:
            if (now - self.start_time).nanoseconds * 1e-9 < self.start_delay:
                return
            self.send_next()
            return

        if not self.waiting:
            return

        elapsed = (now - self.goal_time).nanoseconds * 1e-9
        # Ignora um "reached" residual do waypoint anterior nos primeiros 0.5 s
        if self.reached and elapsed > 0.5:
            self.get_logger().info(
                f'Waypoint {self.index + 1} alcancado em {elapsed:.1f} s.')
            self.waiting = False
            self.reached = False
            self.send_next()
            return

        if elapsed > self.timeout:
            self.get_logger().warn(
                f'Timeout de {self.timeout:.0f} s no waypoint '
                f'{self.index + 1}; seguindo para o proximo.')
            self.waiting = False
            self.send_next()


def main(args=None):
    rclpy.init(args=args)
    node = WaypointFollower()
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
