#!/usr/bin/env python3
"""Atividade 4 - Sensores e trajetoria em 8 usando dados dos sensores."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('robotica_praticas')

    args = [
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('world', default_value='empty.world'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('imu_noise', default_value='0.01',
                              description='Ruido da IMU (rad/s e m/s^2)'),
        DeclareLaunchArgument('imu_orientation_noise', default_value='0.01',
                              description='Ruido de orientacao da IMU (rad)'),
        DeclareLaunchArgument('gps_noise', default_value='0.2',
                              description='Ruido do GPS (m)'),
        DeclareLaunchArgument('lidar_noise', default_value='0.02',
                              description='Ruido do Lidar 2D (m)'),
        DeclareLaunchArgument('camera_noise', default_value='0.01'),
        DeclareLaunchArgument('figure8_mode', default_value='feedforward'),
        DeclareLaunchArgument('csv_path', default_value='/tmp/figure8_sensores.csv'),
        DeclareLaunchArgument('run_figure8', default_value='true',
                              description='Rodar a trajetoria em 8 (use false para so sensores)'),
        DeclareLaunchArgument('teleop', default_value='false',
                              description='Abrir teleop_twist_keyboard em um terminal'),
        DeclareLaunchArgument('record_sensors', default_value='true',
                              description='Gravar IMU/GPS em CSV para o PlotJuggler'),
        DeclareLaunchArgument('sensor_csv_path',
                              default_value='/tmp/atividade4_sensores.csv',
                              description='Arquivo CSV gerado pelo sensor_csv'),
    ]

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg, 'launch', 'bringup.launch.py'])),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'world': LaunchConfiguration('world'),
            'rviz': LaunchConfiguration('rviz'),
            'rviz_config': 'atividade4.rviz',
            'imu_noise': LaunchConfiguration('imu_noise'),
            'imu_orientation_noise': LaunchConfiguration('imu_orientation_noise'),
            'gps_noise': LaunchConfiguration('gps_noise'),
            'lidar_noise': LaunchConfiguration('lidar_noise'),
            'camera_noise': LaunchConfiguration('camera_noise'),
        }.items())

    sensor_pose = Node(
        package='robotica_praticas',
        executable='sensor_pose',
        name='sensor_pose',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'odom_topic': '/odom',
            'imu_topic': '/imu/data',
            'output_topic': '/odometry/sensor_fused',
        }])

    sensor_csv = Node(
        package='robotica_praticas',
        executable='sensor_csv',
        name='sensor_csv',
        output='screen',
        condition=IfCondition(LaunchConfiguration('record_sensors')),
        parameters=[{
            'use_sim_time': True,
            'csv_path': LaunchConfiguration('sensor_csv_path'),
        }])

    figure8 = Node(
        package='robotica_praticas',
        executable='figure8',
        name='figure8',
        output='screen',
        condition=IfCondition(LaunchConfiguration('run_figure8')),
        parameters=[{
            'use_sim_time': True,
            'config_file': PathJoinSubstitution(
                [pkg, 'config', 'figure8.yaml']),
            'pose_topic_override': '/odometry/sensor_fused',
            'mode_override': LaunchConfiguration('figure8_mode'),
            'csv_path_override': LaunchConfiguration('csv_path'),
        }])

    teleop = ExecuteProcess(
        cmd=['gnome-terminal', '--', 'bash', '-lc',
             'ros2 run teleop_twist_keyboard teleop_twist_keyboard'],
        condition=IfCondition(LaunchConfiguration('teleop')),
        output='screen')

    return LaunchDescription(args + [
        bringup, sensor_pose, sensor_csv, figure8, teleop])
