#!/usr/bin/env python3
"""Controle de pose (Atividade 3).

Le a pose desejada de /goal_pose (geometry_msgs/PoseStamped) e a pose atual
de um topico de odometria, e publica /cmd_vel.

Dois modos:
    continuous -> controle continuo (distancia, rumo e orientacao)
    three_step -> bonus: rotaciona, translada e rotaciona

Os ganhos do PID vem de config/pose_controller.yaml.
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray

from .geometry import clamp, normalize_angle, quaternion_to_yaw
from .pid import PID


class PoseController(Node):

    def __init__(self):
        super().__init__('pose_controller')

        self.declare_parameter('control_mode', 'continuous')
        self.declare_parameter('pose_topic', '/groundtruth/odom')
        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('position_tolerance', 0.08)
        self.declare_parameter('angle_tolerance', 0.06)
        self.declare_parameter('max_linear_velocity', 0.55)
        self.declare_parameter('max_angular_velocity', 1.8)
        self.declare_parameter('min_linear_velocity', 0.03)
        self.declare_parameter('kp_distance', 1.2)
        self.declare_parameter('ki_distance', 0.0)
        self.declare_parameter('kd_distance', 0.0)
        self.declare_parameter('kp_bearing', 1.6)
        self.declare_parameter('ki_bearing', 0.0)
        self.declare_parameter('kd_bearing', 0.02)
        self.declare_parameter('kp_orientation', 1.8)
        self.declare_parameter('ki_orientation', 0.0)
        self.declare_parameter('kd_orientation', 0.03)

        self.control_mode = str(
            self.get_parameter('control_mode').value).lower()
        self.pose_topic = self.get_parameter('pose_topic').value
        self.goal_topic = self.get_parameter('goal_topic').value
        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        rate = float(self.get_parameter('control_rate').value)

        self.pos_tol = float(self.get_parameter('position_tolerance').value)
        self.ang_tol = float(self.get_parameter('angle_tolerance').value)
        self.max_v = float(self.get_parameter('max_linear_velocity').value)
        self.max_w = float(self.get_parameter('max_angular_velocity').value)
        self.min_v = float(self.get_parameter('min_linear_velocity').value)

        self.pid_dist = PID(
            self.get_parameter('kp_distance').value,
            self.get_parameter('ki_distance').value,
            self.get_parameter('kd_distance').value,
            output_limit=self.max_v, integral_limit=1.0)
        self.pid_bearing = PID(
            self.get_parameter('kp_bearing').value,
            self.get_parameter('ki_bearing').value,
            self.get_parameter('kd_bearing').value,
            output_limit=self.max_w, integral_limit=1.0)
        self.pid_orientation = PID(
            self.get_parameter('kp_orientation').value,
            self.get_parameter('ki_orientation').value,
            self.get_parameter('kd_orientation').value,
            output_limit=self.max_w, integral_limit=1.0)

        self.pose = None
        self.goal = None
        self.goal_received = False
        self.reached = False
        self.state = 'IDLE'
        self.last_time = None
        self.stop_published = True

        self.pub_cmd = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.pub_reached = self.create_publisher(
            Bool, '/pose_controller/reached', 10)
        self.pub_status = self.create_publisher(
            Float32MultiArray, '/pose_controller/status', 10)

        self.create_subscription(
            Odometry, self.pose_topic, self.pose_callback, 20)
        self.create_subscription(
            PoseStamped, self.goal_topic, self.goal_callback, 10)
        self.timer = self.create_timer(1.0 / rate, self.step)

        self.get_logger().info(
            f'Controle de pose | modo={self.control_mode} | '
            f'pose={self.pose_topic} | goal={self.goal_topic}')

    # ------------------------------------------------------------------
    def pose_callback(self, msg):
        self.pose = (msg.pose.pose.position.x,
                     msg.pose.pose.position.y,
                     quaternion_to_yaw(msg.pose.pose.orientation.x,
                                       msg.pose.pose.orientation.y,
                                       msg.pose.pose.orientation.z,
                                       msg.pose.pose.orientation.w))

    def goal_callback(self, msg):
        theta = quaternion_to_yaw(msg.pose.orientation.x,
                                  msg.pose.orientation.y,
                                  msg.pose.orientation.z,
                                  msg.pose.orientation.w)
        self.goal = (msg.pose.position.x, msg.pose.position.y, theta)
        self.goal_received = True
        self.reached = False
        self.stop_published = False
        self.pid_dist.reset()
        self.pid_bearing.reset()
        self.pid_orientation.reset()
        self.state = 'ALIGN' if self.control_mode == 'three_step' else 'RUN'
        self.get_logger().info(
            f'Novo objetivo: x={self.goal[0]:.2f} y={self.goal[1]:.2f} '
            f'theta={math.degrees(theta):.1f} deg')

    def publish_stop(self):
        self.pub_cmd.publish(Twist())
        self.stop_published = True

    def publish_reached(self, value, rho=0.0, alpha=0.0, beta=0.0):
        self.pub_reached.publish(Bool(data=bool(value)))
        self.pub_status.publish(Float32MultiArray(
            data=[float(rho), float(alpha), float(beta),
                  1.0 if value else 0.0]))

    # ------------------------------------------------------------------
    def step(self):
        now = self.get_clock().now()
        dt = 0.0 if self.last_time is None else (
            (now - self.last_time).nanoseconds * 1e-9)
        self.last_time = now

        if self.pose is None or self.goal is None or not self.goal_received:
            if not self.stop_published:
                self.publish_stop()
            return
        if dt <= 0.0:
            return

        x, y, yaw = self.pose
        gx, gy, gtheta = self.goal
        dx = gx - x
        dy = gy - y
        rho = math.hypot(dx, dy)
        final_heading_error = normalize_angle(gtheta - yaw)

        if self.reached:
            self.publish_stop()
            self.publish_reached(True, rho, 0.0, final_heading_error)
            return

        if self.control_mode == 'three_step':
            v, w = self.three_step(rho, dx, dy, yaw, gtheta,
                                   final_heading_error, dt)
        else:
            v, w = self.continuous(rho, dx, dy, yaw, gtheta,
                                   final_heading_error, dt)

        # Teste de chegada
        if rho < self.pos_tol and abs(final_heading_error) < self.ang_tol:
            if not self.reached:
                self.get_logger().info(
                    f'Objetivo alcancado (rho={rho:.3f} m, '
                    f'erro theta={math.degrees(final_heading_error):.1f} deg)')
            self.reached = True
            self.state = 'REACHED'
            self.publish_stop()
            self.publish_reached(True, rho, 0.0, final_heading_error)
            return

        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.pub_cmd.publish(cmd)
        self.publish_reached(False, rho, math.atan2(dy, dx) - yaw,
                             final_heading_error)

    def continuous(self, rho, dx, dy, yaw, gtheta, final_error, dt):
        alpha = normalize_angle(math.atan2(dy, dx) - yaw)
        beta = normalize_angle(gtheta - yaw - alpha)

        if rho < self.pos_tol:
            # So falta orientar
            w = self.pid_orientation.update(final_error, dt)
            return 0.0, clamp(w, -self.max_w, self.max_w)

        if abs(alpha) > 1.05:
            # Primeiro aponta para o objetivo
            w = self.pid_bearing.update(alpha, dt)
            return 0.0, clamp(w, -self.max_w, self.max_w)

        v = self.pid_dist.update(rho, dt) * max(0.0, math.cos(alpha))
        if 0.0 < v < self.min_v:
            v = self.min_v
        w = (self.pid_bearing.update(alpha, dt)
             + 0.6 * self.pid_orientation.update(beta, dt))
        return (clamp(v, 0.0, self.max_v),
                clamp(w, -self.max_w, self.max_w))

    def three_step(self, rho, dx, dy, yaw, gtheta, final_error, dt):
        if self.state == 'ALIGN':
            target = math.atan2(dy, dx)
            err = normalize_angle(target - yaw)
            if rho < self.pos_tol:
                self.state = 'FINAL'
                self.pid_orientation.reset()
                return 0.0, 0.0
            if abs(err) < self.ang_tol:
                self.state = 'TRANSLATE'
                self.pid_dist.reset()
                self.pid_orientation.reset()
                self.get_logger().info('Manobra 1 concluida: transladando.')
            w = self.pid_orientation.update(err, dt)
            return 0.0, clamp(w, -self.max_w, self.max_w)

        if self.state == 'TRANSLATE':
            target = math.atan2(dy, dx)
            heading_error = normalize_angle(target - yaw)
            v = self.pid_dist.update(rho, dt) * max(
                0.0, math.cos(heading_error))
            if 0.0 < v < self.min_v:
                v = self.min_v
            w = self.pid_orientation.update(heading_error, dt)
            if rho < self.pos_tol:
                self.state = 'FINAL'
                self.pid_orientation.reset()
                self.get_logger().info('Manobra 2 concluida: orientando.')
            return (clamp(v, 0.0, self.max_v),
                    clamp(w, -self.max_w, self.max_w))

        # FINAL
        w = self.pid_orientation.update(final_error, dt)
        return 0.0, clamp(w, -self.max_w, self.max_w)


def main(args=None):
    rclpy.init(args=args)
    node = PoseController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
