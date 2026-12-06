#!/usr/bin/env python3
"""Atividade 3 - Controle de pose, missao por waypoints e trajetoria em 8.

Exemplos:
  ros2 launch robotica_praticas atividade3.launch.py demo:=figure8
  ros2 launch robotica_praticas atividade3.launch.py demo:=pose
  ros2 launch robotica_praticas atividade3.launch.py demo:=waypoints pose_mode:=three_step
  ros2 launch robotica_praticas atividade3.launch.py demo:=figure8 figure8_mode:=open_loop
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def demo_is(*values):
    parts = []
    for i, value in enumerate(values):
        if i:
            parts.append(' or ')
        parts.extend(["'", LaunchConfiguration('demo'), "' == '", value, "'"])
    return IfCondition(PythonExpression(parts))


def generate_launch_description():
    pkg = FindPackageShare('robotica_praticas')

    args = [
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('world', default_value='empty.world'),
        DeclareLaunchArgument('demo', default_value='figure8',
                              description='figure8 | pose | waypoints'),
        DeclareLaunchArgument('pose_mode', default_value='continuous',
                              description='continuous | three_step'),
        DeclareLaunchArgument('figure8_mode', default_value='feedforward',
                              description='open_loop | feedback | feedforward'),
        DeclareLaunchArgument('pose_source', default_value='/groundtruth/odom',
                              description='Topico de odometria usado no controle'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('csv_path', default_value='/tmp/figure8.csv'),
        DeclareLaunchArgument('omega', default_value='0.0',
                              description='Sobrescreve o Omega do figure8.yaml (0 = usa YAML)'),
        DeclareLaunchArgument('periods', default_value='0.0',
                              description='Sobrescreve os periodos do figure8.yaml (0 = usa YAML)'),
        DeclareLaunchArgument('plotjuggler', default_value='false',
                              description='Abrir o PlotJuggler junto com a simulacao'),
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

    pose_controller = Node(
        package='robotica_praticas',
        executable='pose_controller',
        name='pose_controller',
        output='screen',
        condition=demo_is('pose', 'waypoints'),
        parameters=[
            PathJoinSubstitution([pkg, 'config', 'pose_controller.yaml']),
            {
                'use_sim_time': True,
                'control_mode': LaunchConfiguration('pose_mode'),
                'pose_topic': LaunchConfiguration('pose_source'),
            },
        ])

    waypoint_follower = Node(
        package='robotica_praticas',
        executable='waypoint_follower',
        name='waypoint_follower',
        output='screen',
        condition=demo_is('waypoints'),
        parameters=[{
            'use_sim_time': True,
            'waypoints_file': PathJoinSubstitution(
                [pkg, 'config', 'waypoints.yaml']),
            'start_delay': 4.0,
        }])

    figure8 = Node(
        package='robotica_praticas',
        executable='figure8',
        name='figure8',
        output='screen',
        condition=demo_is('figure8'),
        parameters=[{
            'use_sim_time': True,
            'config_file': PathJoinSubstitution(
                [pkg, 'config', 'figure8.yaml']),
            'pose_topic_override': LaunchConfiguration('pose_source'),
            'mode_override': LaunchConfiguration('figure8_mode'),
            'csv_path_override': LaunchConfiguration('csv_path'),
            'omega_override': ParameterValue(
                LaunchConfiguration('omega'), value_type=float),
            'periods_override': ParameterValue(
                LaunchConfiguration('periods'), value_type=float),
        }])

    # Abre o PlotJuggler depois que os tópicos do figure8 já existem.
    plotjuggler = TimerAction(
        period=15.0,
        actions=[ExecuteProcess(
            cmd=['ros2', 'run', 'plotjuggler', 'plotjuggler'],
            condition=IfCondition(LaunchConfiguration('plotjuggler')),
            output='screen')])

    return LaunchDescription(args + [
        bringup, pose_controller, waypoint_follower, figure8, plotjuggler])
