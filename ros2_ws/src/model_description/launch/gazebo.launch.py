#!/usr/bin/env python3
"""Atividade 1: sobe o Gazebo e carrega o modelo SDF com malhas COLLADA."""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, SetEnvironmentVariable,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('model_description')

    args = [
        DeclareLaunchArgument('gui', default_value='true',
                              description='Abrir o cliente grafico do Gazebo'),
        DeclareLaunchArgument('teleop', default_value='false',
                              description='Abrir teleop_twist_keyboard'),
        DeclareLaunchArgument('verbose', default_value='false',
                              description='Saida verbosa do gzserver'),
    ]

    model_path = PathJoinSubstitution([pkg, 'models'])
    model_file = PathJoinSubstitution(
        [pkg, 'models', 'model_description', 'model.sdf'])
    world_file = PathJoinSubstitution([pkg, 'worlds', 'empty.world'])

    set_model_path = SetEnvironmentVariable(
        'GAZEBO_MODEL_PATH',
        [model_path, ':/usr/share/gazebo-11/models'])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('gazebo_ros'), 'launch',
                                  'gazebo.launch.py'])),
        launch_arguments={
            'world': world_file,
            'gui': LaunchConfiguration('gui'),
            'verbose': LaunchConfiguration('verbose'),
        }.items())

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        output='screen',
        arguments=[
            '-file', model_file,
            '-entity', 'model_description',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.02',
        ])

    teleop = ExecuteProcess(
        cmd=['gnome-terminal', '--', 'bash', '-lc',
             'ros2 run teleop_twist_keyboard teleop_twist_keyboard'],
        condition=IfCondition(LaunchConfiguration('teleop')),
        output='screen')

    return LaunchDescription(args + [
        set_model_path,
        gazebo,
        TimerAction(period=3.0, actions=[spawn_entity]),
        teleop,
    ])
