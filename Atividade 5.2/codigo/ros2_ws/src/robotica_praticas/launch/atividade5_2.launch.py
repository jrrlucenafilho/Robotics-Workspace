#!/usr/bin/env python3
"""Atividade 5.2 - SLAM 2D com slam_toolbox.

Cenarios (arg scenario):
  none  -> odometria groundtruth + lidar sem ruido
  lidar -> odometria groundtruth + lidar com ruido
  odom  -> odometria com ruido + lidar sem ruido
  both  -> odometria e lidar com ruido (usado no robo sequestrado)

Modos (arg mode):
  mapping      -> construcao do mapa
  localization -> localizacao com mapa serializado (map_file)

Exemplos:
  ros2 launch robotica_praticas atividade5_2.launch.py scenario:=none
  ros2 launch robotica_praticas atividade5_2.launch.py scenario:=both teleop:=true
  ros2 launch robotica_praticas atividade5_2.launch.py mode:=localization \
       map_file:=/tmp/slam_maps/room
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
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
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('scenario', default_value='none',
                              description='none | lidar | odom | both'),
        DeclareLaunchArgument('mode', default_value='mapping',
                              description='mapping | localization'),
        DeclareLaunchArgument('map_file',
                              default_value='/tmp/slam_maps/room',
                              description='Mapa serializado (sem extensao)'),
        DeclareLaunchArgument('teleop', default_value='false'),
    ]

    lidar_noise = PythonExpression([
        "'0.03' if '", LaunchConfiguration('scenario'),
        "' in ('lidar', 'both') else '0.0'"])

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg, 'launch', 'bringup.launch.py'])),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'world': 'slam_room.world',
            'rviz': LaunchConfiguration('rviz'),
            'rviz_config': 'slam.rviz',
            'odom_bridge': 'false',
            'lidar_noise': lidar_noise,
            'imu_noise': '0.005',
            'imu_orientation_noise': '0.005',
            'gps_noise': '0.2',
        }.items())

    odom_topic = PythonExpression([
        "'/diff_drive_controller/odom' if '", LaunchConfiguration('scenario'),
        "' in ('odom', 'both') else '/groundtruth/odom'"])

    odom_noise = ParameterValue(PythonExpression([
        "True if '", LaunchConfiguration('scenario'),
        "' in ('odom', 'both') else False"]), value_type=bool)

    odom_bridge = Node(
        package='robotica_praticas',
        executable='odom_tf_bridge',
        name='odom_tf_bridge',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'odom_topic': odom_topic,
            'output_topic': '/odom_used',
            'publish_tf': True,
            'publish_odom': True,
            'noise_enabled': odom_noise,
            'noise_xy_per_m': 0.08,
            'noise_yaw_per_rad': 0.08,
            'bias_xy_per_m': 0.02,
            'bias_yaw_per_rad': 0.02,
        }])

    mapping = IfCondition(PythonExpression([
        "'", LaunchConfiguration('mode'), "' == 'mapping'"]))

    localization = IfCondition(PythonExpression([
        "'", LaunchConfiguration('mode'), "' == 'localization'"]))

    slam_mapping = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        condition=mapping,
        parameters=[
            PathJoinSubstitution(
                [pkg, 'config', 'slam_toolbox_mapping.yaml']),
            {'use_sim_time': True},
        ])

    # localization_slam_toolbox_node faz apenas scan matching local. Depois
    # de um salto grande (robo sequestrado), publique /initialpose com o
    # 2D Pose Estimate do RViz ou com tools/relocalize_slam.sh.
    slam_localization = Node(
        package='slam_toolbox',
        executable='localization_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        condition=localization,
        parameters=[
            PathJoinSubstitution(
                [pkg, 'config', 'slam_toolbox_localization.yaml']),
            {
                'use_sim_time': True,
                'map_file_name': LaunchConfiguration('map_file'),
            },
        ])

    teleop = ExecuteProcess(
        cmd=['gnome-terminal', '--', 'bash', '-lc',
             'ros2 run teleop_twist_keyboard teleop_twist_keyboard'],
        condition=IfCondition(LaunchConfiguration('teleop')),
        output='screen')

    return LaunchDescription(args + [
        bringup, odom_bridge, slam_mapping, slam_localization, teleop])
