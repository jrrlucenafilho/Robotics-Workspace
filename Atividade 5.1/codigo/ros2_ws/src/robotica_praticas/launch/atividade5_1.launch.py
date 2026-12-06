#!/usr/bin/env python3
"""Atividade 5.1 - Filtro de Kalman (robot_localization) + trajetoria em 8."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('robotica_praticas')

    args = [
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('world', default_value='empty.world'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('odom_noise', default_value='false',
                              description='Adicionar ruido na odometria de entrada do EKF'),
        DeclareLaunchArgument('odom_noise_xy', default_value='0.10'),
        DeclareLaunchArgument('odom_noise_yaw', default_value='0.10'),
        DeclareLaunchArgument('imu_noise', default_value='0.01'),
        DeclareLaunchArgument('imu_orientation_noise', default_value='0.01'),
        DeclareLaunchArgument('gps_noise', default_value='0.2'),
        DeclareLaunchArgument('lidar_noise', default_value='0.02'),
        DeclareLaunchArgument('camera_noise', default_value='0.01'),
        DeclareLaunchArgument('figure8_mode', default_value='feedforward'),
        DeclareLaunchArgument('csv_path', default_value='/tmp/figure8_ekf.csv'),
        DeclareLaunchArgument('record_states', default_value='true',
                              description='Gravar groundtruth/raw/EKF/desejado em CSV'),
        DeclareLaunchArgument('state_csv_path',
                              default_value='/tmp/atividade5_1_estados.csv',
                              description='CSV dos estados para o PlotJuggler'),
    ]

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg, 'launch', 'bringup.launch.py'])),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'world': LaunchConfiguration('world'),
            'rviz': LaunchConfiguration('rviz'),
            'rviz_config': 'atividade5_1.rviz',
            'odom_bridge': 'false',
            'imu_noise': LaunchConfiguration('imu_noise'),
            'imu_orientation_noise': LaunchConfiguration('imu_orientation_noise'),
            'gps_noise': LaunchConfiguration('gps_noise'),
            'lidar_noise': LaunchConfiguration('lidar_noise'),
            'camera_noise': LaunchConfiguration('camera_noise'),
        }.items())

    odom_noise_node = Node(
        package='robotica_praticas',
        executable='odom_tf_bridge',
        name='odom_noise',
        output='screen',
        condition=IfCondition(LaunchConfiguration('odom_noise')),
        parameters=[{
            'use_sim_time': True,
            'odom_topic': '/diff_drive_controller/odom',
            'output_topic': '/odom_noisy',
            'publish_tf': False,
            'publish_odom': True,
            'noise_enabled': True,
            'noise_xy_per_m': ParameterValue(
                LaunchConfiguration('odom_noise_xy'), value_type=float),
            'noise_yaw_per_rad': ParameterValue(
                LaunchConfiguration('odom_noise_yaw'), value_type=float),
            'bias_xy_per_m': 0.02,
            'bias_yaw_per_rad': 0.02,
        }])

    odom_source = PythonExpression([
        "'/odom_noisy' if '", LaunchConfiguration('odom_noise'),
        "' == 'true' else '/diff_drive_controller/odom'"])

    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            PathJoinSubstitution([pkg, 'config', 'ekf.yaml']),
            {
                'use_sim_time': True,
                'odom0': odom_source,
            },
        ])

    state_csv = Node(
        package='robotica_praticas',
        executable='state_csv',
        name='state_csv',
        output='screen',
        condition=IfCondition(LaunchConfiguration('record_states')),
        parameters=[{
            'use_sim_time': True,
            'raw_topic': odom_source,
            'csv_path': LaunchConfiguration('state_csv_path'),
        }])

    figure8 = Node(
        package='robotica_praticas',
        executable='figure8',
        name='figure8',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'config_file': PathJoinSubstitution(
                [pkg, 'config', 'figure8.yaml']),
            'pose_topic_override': '/odometry/filtered',
            'mode_override': LaunchConfiguration('figure8_mode'),
            'csv_path_override': LaunchConfiguration('csv_path'),
        }])

    return LaunchDescription(args + [
        bringup, odom_noise_node, ekf, state_csv, figure8])
