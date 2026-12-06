#!/usr/bin/env python3
"""Seguimento da trajetoria em 8 (Atividades 3, 4 e 5.1).

A trajetoria e parametrizada por
    x(t) = A * sin(omega*t)
    y(t) = B * sin(2*omega*t)

Modos:
    open_loop  -> v = v_ff, w = w_ff
    feedback   -> Kff = 0 (somente realimentacao)
    feedforward-> v = v_ff*cos(eth) + Kx*ex,
                  w = w_ff + Ky*v_ff*ey + Ktheta*eth

Os parametros sao lidos de um arquivo YAML (config/figure8.yaml).
"""

import csv
import math
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist, Vector3Stamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray

from .geometry import (clamp, normalize_angle, quaternion_from_euler,
                       quaternion_to_yaw)


def wrap(angle):
    return normalize_angle(angle)


class Figure8(Node):

    def __init__(self):
        super().__init__('figure8')
        self.declare_parameter('config_file', '')
        self.declare_parameter('pose_topic_override', '')
        self.declare_parameter('mode_override', '')
        self.declare_parameter('csv_path_override', '')
        self.declare_parameter('omega_override', 0.0)
        self.declare_parameter('periods_override', 0.0)
        config_file = self.get_parameter('config_file').value
        if not config_file:
            config_file = os.path.join(
                get_package_share_directory('robotica_praticas'),
                'config', 'figure8.yaml')

        with open(config_file, 'r', encoding='utf-8') as stream:
            cfg = yaml.safe_load(stream)

        traj = cfg.get('trajectory', {})
        ctrl = cfg.get('control', {})
        self.A = float(traj.get('A', 1.0))
        self.B = float(traj.get('B', 2.0))
        self.omega = float(traj.get('omega', 0.5))
        self.periods = float(traj.get('periods', 2.0))

        self.mode = str(ctrl.get('mode', 'feedforward')).lower()
        self.Kff = float(ctrl.get('Kff', 1.0))
        self.Kx = float(ctrl.get('Kx', 1.0))
        self.Ky = float(ctrl.get('Ky', 2.0))
        self.Ktheta = float(ctrl.get('Ktheta', 1.5))
        self.max_v = float(ctrl.get('max_v', 0.65))
        self.max_w = float(ctrl.get('max_w', 1.8))
        self.align_before_start = bool(ctrl.get('align_before_start', True))
        self.align_tolerance = float(ctrl.get('align_tolerance', 0.05))
        self.settle_time = float(ctrl.get('settle_time', 1.0))

        self.pose_topic = str(cfg.get('pose_topic', '/groundtruth/odom'))
        self.publish_rate = float(cfg.get('publish_rate', 50.0))
        self.start_delay = float(cfg.get('start_delay', 2.0))
        self.stop_at_end = bool(cfg.get('stop_at_end', True))
        self.csv_path = str(cfg.get('csv_path', ''))

        pose_override = self.get_parameter('pose_topic_override').value
        if pose_override:
            self.pose_topic = str(pose_override)
        mode_override = self.get_parameter('mode_override').value
        if mode_override:
            self.mode = str(mode_override).lower()
        csv_override = self.get_parameter('csv_path_override').value
        if csv_override:
            self.csv_path = str(csv_override)
        omega_override = float(self.get_parameter('omega_override').value)
        if omega_override > 0.0:
            self.omega = omega_override
        periods_override = float(
            self.get_parameter('periods_override').value)
        if periods_override > 0.0:
            self.periods = periods_override

        self.get_logger().info(f'Configuracao: {config_file}')
        self.get_logger().info(
            f'Trajetoria A={self.A} B={self.B} omega={self.omega} '
            f'periodos={self.periods} | modo={self.mode} Kff={self.Kff}')
        self.get_logger().info(f'Pose usada no controle: {self.pose_topic}')

        # Estado
        self.pose = None             # (x, y, yaw)
        self.path_desired = Path()
        self.path_desired.header.frame_id = 'odom'
        self.path_actual = Path()
        self.path_actual.header.frame_id = 'odom'
        self.first_pose_time = None
        self.traj_start = None
        self.state = 'WAIT_POSE'
        self.sum_sq_pos = 0.0
        self.sum_sq_theta = 0.0
        self.n_samples = 0
        self.finished = False
        self.csv_file = None
        self.csv_writer = None
        if self.csv_path:
            os.makedirs(os.path.dirname(os.path.abspath(self.csv_path)),
                        exist_ok=True)
            self.csv_file = open(self.csv_path, 'w', newline='',
                                 encoding='utf-8')
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(
                ['t', 'xd', 'yd', 'thetad', 'x', 'y', 'theta',
                 'ex', 'ey', 'etheta', 'v', 'w'])

        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_desired = self.create_publisher(
            PoseStamped, '/figure8/desired', 10)
        self.pub_actual = self.create_publisher(
            PoseStamped, '/figure8/actual', 10)
        self.pub_path_desired = self.create_publisher(
            Path, '/figure8/path_desired', 10)
        self.pub_path_actual = self.create_publisher(
            Path, '/figure8/path_actual', 10)
        self.pub_error = self.create_publisher(
            Vector3Stamped, '/figure8/error', 10)
        self.pub_rmse = self.create_publisher(
            Float32MultiArray, '/figure8/rmse', 10)
        self.pub_active = self.create_publisher(Bool, '/figure8/active', 10)

        self.create_subscription(Odometry, self.pose_topic, self.pose_cb, 20)
        self.timer = self.create_timer(1.0 / self.publish_rate, self.step)

    def pose_cb(self, msg):
        self.pose = (msg.pose.pose.position.x,
                     msg.pose.pose.position.y,
                     quaternion_to_yaw(msg.pose.pose.orientation.x,
                                       msg.pose.pose.orientation.y,
                                       msg.pose.pose.orientation.z,
                                       msg.pose.pose.orientation.w))

    # ------------------------------------------------------------------
    def desired(self, t):
        w = self.omega
        xd = self.A * math.sin(w * t)
        yd = self.B * math.sin(2.0 * w * t)
        dx = self.A * w * math.cos(w * t)
        dy = 2.0 * self.B * w * math.cos(2.0 * w * t)
        ddx = -self.A * w * w * math.sin(w * t)
        ddy = -4.0 * self.B * w * w * math.sin(2.0 * w * t)
        vff = math.hypot(dx, dy)
        denom = dx * dx + dy * dy
        wff = (dx * ddy - dy * ddx) / denom if denom > 1e-9 else 0.0
        thetad = math.atan2(dy, dx)
        return xd, yd, thetad, vff, wff

    def publish_pose(self, publisher, x, y, theta, stamp):
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'odom'
        msg.pose.position.x = x
        msg.pose.position.y = y
        q = quaternion_from_euler(0.0, 0.0, theta)
        msg.pose.orientation.x = q[0]
        msg.pose.orientation.y = q[1]
        msg.pose.orientation.z = q[2]
        msg.pose.orientation.w = q[3]
        publisher.publish(msg)
        return msg

    def append_path(self, path, pose, publisher):
        path.header.stamp = pose.header.stamp
        path.poses.append(pose)
        if len(path.poses) > 20000:
            del path.poses[:5000]
        publisher.publish(path)

    def stop(self):
        if not rclpy.ok():
            return
        self.pub_cmd.publish(Twist())
        self.pub_active.publish(Bool(data=False))

    def finish(self):
        self.finished = True
        self.state = 'DONE'
        self.stop()
        if self.n_samples > 0:
            rmse_pos = math.sqrt(self.sum_sq_pos / self.n_samples)
            rmse_theta = math.sqrt(self.sum_sq_theta / self.n_samples)
        else:
            rmse_pos = 0.0
            rmse_theta = 0.0
        self.pub_rmse.publish(Float32MultiArray(
            data=[rmse_pos, rmse_theta, float(self.n_samples)]))
        self.get_logger().info(
            f'FIM | RMSE posicao = {rmse_pos:.4f} m | '
            f'RMSE theta = {rmse_theta:.4f} rad | '
            f'amostras = {self.n_samples}')
        if self.csv_file is not None:
            self.csv_file.flush()
            self.csv_file.close()
            self.csv_file = None
            self.get_logger().info(f'CSV salvo em {self.csv_path}')

    # ------------------------------------------------------------------
    def step(self):
        if self.finished:
            return

        now = self.get_clock().now()
        if self.pose is None:
            self.state = 'WAIT_POSE'
            return

        if self.first_pose_time is None:
            self.first_pose_time = now
            self.get_logger().info('Pose recebida; aguardando start_delay...')
            return

        elapsed = (now - self.first_pose_time).nanoseconds * 1e-9
        if self.state == 'WAIT_POSE' and elapsed < self.start_delay:
            return

        x, y, yaw = self.pose
        stamp = now.to_msg()

        # ------------------------------------------------------------ ALIGN
        if self.state in ('WAIT_POSE', 'ALIGN'):
            _, _, thetad0, _, _ = self.desired(0.0)
            err = wrap(thetad0 - yaw)
            if self.align_before_start and abs(err) > self.align_tolerance:
                if self.state != 'ALIGN':
                    self.get_logger().info(
                        f'Alinhando com a tangente inicial '
                        f'({math.degrees(thetad0):.1f} deg)...')
                self.state = 'ALIGN'
                cmd = Twist()
                cmd.angular.z = clamp(1.2 * err, -self.max_w, self.max_w)
                self.pub_cmd.publish(cmd)
                des = self.publish_pose(
                    self.pub_desired, 0.0, 0.0, thetad0, stamp)
                act = self.publish_pose(
                    self.pub_actual, x, y, yaw, stamp)
                self.append_path(self.path_desired, des,
                                 self.pub_path_desired)
                self.append_path(self.path_actual, act,
                                 self.pub_path_actual)
                self.pub_active.publish(Bool(data=True))
                return
            self.traj_start = now
            self.state = 'RUN'
            self.path_desired = Path()
            self.path_desired.header.frame_id = 'odom'
            self.path_actual = Path()
            self.path_actual.header.frame_id = 'odom'
            self.get_logger().info('Iniciando trajetoria em 8.')

        if self.state != 'RUN':
            return

        t = (now - self.traj_start).nanoseconds * 1e-9
        duration = self.periods * 2.0 * math.pi / self.omega
        if t > duration:
            self.finish()
            return

        xd, yd, thetad, vff, wff = self.desired(t)

        # Erro no frame do robo
        dx = xd - x
        dy = yd - y
        ex = math.cos(yaw) * dx + math.sin(yaw) * dy
        ey = -math.sin(yaw) * dx + math.cos(yaw) * dy
        eth = wrap(thetad - yaw)

        if self.mode == 'open_loop':
            v = vff
            w = wff
        else:
            v = self.Kff * vff * math.cos(eth) + self.Kx * ex
            w = (self.Kff * wff
                 + self.Ky * vff * ey
                 + self.Ktheta * eth)

        v = clamp(v, -self.max_v, self.max_v)
        w = clamp(w, -self.max_w, self.max_w)

        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self.pub_cmd.publish(cmd)

        des = self.publish_pose(self.pub_desired, xd, yd, thetad, stamp)
        act = self.publish_pose(self.pub_actual, x, y, yaw, stamp)
        self.append_path(self.path_desired, des, self.pub_path_desired)
        self.append_path(self.path_actual, act, self.pub_path_actual)
        err_msg = Vector3Stamped()
        err_msg.header.stamp = stamp
        err_msg.header.frame_id = 'base_footprint'
        err_msg.vector.x = ex
        err_msg.vector.y = ey
        err_msg.vector.z = eth
        self.pub_error.publish(err_msg)
        self.pub_active.publish(Bool(data=True))

        if t >= self.settle_time:
            self.sum_sq_pos += ex * ex + ey * ey
            self.sum_sq_theta += eth * eth
            self.n_samples += 1

        if self.csv_writer is not None:
            self.csv_writer.writerow(
                [f'{t:.4f}', f'{xd:.5f}', f'{yd:.5f}', f'{thetad:.5f}',
                 f'{x:.5f}', f'{y:.5f}', f'{yaw:.5f}',
                 f'{ex:.5f}', f'{ey:.5f}', f'{eth:.5f}',
                 f'{v:.5f}', f'{w:.5f}'])

    def destroy_node(self):
        self.stop()
        if self.csv_file is not None:
            self.csv_file.flush()
            self.csv_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Figure8()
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
