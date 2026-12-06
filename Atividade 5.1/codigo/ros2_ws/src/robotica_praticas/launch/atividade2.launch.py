#!/usr/bin/env python3
"""Atividade 2 - Controle de velocidade + teleoperacao."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('robotica_praticas')

    args = [
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('world', default_value='empty.world'),
        DeclareLaunchArgument('teleop', default_value='false',
                              description='Abrir teleop_twist_keyboard em um terminal'),
        DeclareLaunchArgument('rviz', default_value='false'),
    ]

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg, 'launch', 'bringup.launch.py'])),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'world': LaunchConfiguration('world'),
            'rviz': LaunchConfiguration('rviz'),
            'rviz_config': 'atividade3.rviz',
        }.items())

    teleop = ExecuteProcess(
        cmd=['gnome-terminal', '--', 'bash', '-lc',
             'ros2 run teleop_twist_keyboard teleop_twist_keyboard'],
        condition=IfCondition(LaunchConfiguration('teleop')),
        output='screen')

    return LaunchDescription(args + [bringup, teleop])
