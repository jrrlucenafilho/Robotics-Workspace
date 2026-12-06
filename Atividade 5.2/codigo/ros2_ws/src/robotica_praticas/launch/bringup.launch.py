#!/usr/bin/env python3
"""Bringup comum: Gazebo + robo + ros2_control + ponte de odometria.

Atividades 2, 3, 4, 5.1 e 5.2 incluem este launch e acrescentam os nos
especificos de cada roteiro.
"""

import os
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, FindExecutable, LaunchConfiguration,
                                  PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('robotica_praticas')

    # O gazebo_ros2_control nao lida bem com caminhos que contem acentos
    # (ex.: "Robótica"). Copiamos o YAML de controle para /tmp e passamos
    # esse caminho ASCII para o plugin.
    controllers_tmp = '/tmp/robotica_praticas_controllers.yaml'
    try:
        shutil.copyfile(
            os.path.join(get_package_share_directory('robotica_praticas'),
                         'config', 'controllers.yaml'),
            controllers_tmp)
    except Exception as exc:  # pragma: no cover
        print(f'[bringup] aviso: nao foi possivel copiar controllers.yaml: {exc}')

    args = [
        DeclareLaunchArgument('gui', default_value='true',
                              description='Abrir o cliente grafico do Gazebo'),
        DeclareLaunchArgument('paused', default_value='false',
                              description='Iniciar o Gazebo pausado'),
        DeclareLaunchArgument('world', default_value='empty.world',
                              description='Arquivo do mundo em worlds/'),
        DeclareLaunchArgument('entity', default_value='robotica_bot',
                              description='Nome da entidade no Gazebo'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.05'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument('imu_noise', default_value='0.002',
                              description='Ruido da IMU (rad/s e m/s^2)'),
        DeclareLaunchArgument('imu_orientation_noise', default_value='0.005',
                              description='Ruido extra de orientacao da IMU (rad)'),
        DeclareLaunchArgument('gps_noise', default_value='0.05',
                              description='Ruido do GPS (m)'),
        DeclareLaunchArgument('lidar_noise', default_value='0.005',
                              description='Ruido do Lidar 2D (m)'),
        DeclareLaunchArgument('camera_noise', default_value='0.005',
                              description='Ruido da camera (0-1)'),
        DeclareLaunchArgument('sensors', default_value='true',
                              description='Carregar plugins dos sensores'),
        DeclareLaunchArgument('p3d', default_value='true',
                              description='Publicar ground truth pelo plugin p3d'),
        DeclareLaunchArgument('odom_bridge', default_value='true',
                              description='Publicar TF odom->base_footprint'),
        DeclareLaunchArgument('odom_bridge_topic',
                              default_value='/diff_drive_controller/odom',
                              description='Topico de odometria usado pela ponte'),
        DeclareLaunchArgument('odom_bridge_output', default_value='/odom',
                              description='Topico de odometria publicado pela ponte'),
        DeclareLaunchArgument('odom_bridge_noise', default_value='false',
                              description='Adicionar ruido na odometria'),
        DeclareLaunchArgument('odom_noise_xy', default_value='0.03',
                              description='Ruido XY por metro percorrido'),
        DeclareLaunchArgument('odom_noise_yaw', default_value='0.03',
                              description='Ruido de yaw por radiano'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('rviz_config', default_value='atividade3.rviz'),
    ]

    world_path = PathJoinSubstitution([pkg, 'worlds',
                                       LaunchConfiguration('world')])
    xacro_file = PathJoinSubstitution([pkg, 'urdf', 'robot.urdf.xacro'])

    robot_description = ParameterValue(
        Command([
            FindExecutable(name='python3'), ' "',
            PathJoinSubstitution([pkg, 'scripts', 'xacro_min.py']), '" "',
            xacro_file, '"',
            ' imu_noise:=', LaunchConfiguration('imu_noise'),
            ' gps_noise:=', LaunchConfiguration('gps_noise'),
            ' lidar_noise:=', LaunchConfiguration('lidar_noise'),
            ' camera_noise:=', LaunchConfiguration('camera_noise'),
            ' enable_sensors:=', LaunchConfiguration('sensors'),
            ' enable_p3d:=', LaunchConfiguration('p3d'),
            ' controllers_yaml:=', controllers_tmp,
        ]),
        value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('gazebo_ros'), 'launch',
                                  'gazebo.launch.py'])),
        launch_arguments={
            'world': world_path,
            'gui': LaunchConfiguration('gui'),
            'pause': LaunchConfiguration('paused'),
            'verbose': 'false',
        }.items())

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }])

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-entity', LaunchConfiguration('entity'),
            '-x', LaunchConfiguration('spawn_x'),
            '-y', LaunchConfiguration('spawn_y'),
            '-z', LaunchConfiguration('spawn_z'),
            '-Y', LaunchConfiguration('spawn_yaw'),
        ])

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=['joint_state_broadcaster',
                   '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '60',
                   '--switch-timeout', '30'])

    diff_drive_controller = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=['diff_drive_controller',
                   '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '60',
                   '--switch-timeout', '30'])

    odom_bridge = Node(
        package='robotica_praticas',
        executable='odom_tf_bridge',
        output='screen',
        condition=IfCondition(LaunchConfiguration('odom_bridge')),
        parameters=[{
            'use_sim_time': True,
            'odom_topic': LaunchConfiguration('odom_bridge_topic'),
            'output_topic': LaunchConfiguration('odom_bridge_output'),
            'noise_enabled': ParameterValue(
                LaunchConfiguration('odom_bridge_noise'), value_type=bool),
            'noise_xy_per_m': ParameterValue(
                LaunchConfiguration('odom_noise_xy'), value_type=float),
            'noise_yaw_per_rad': ParameterValue(
                LaunchConfiguration('odom_noise_yaw'), value_type=float),
            'bias_xy_per_m': 0.01,
            'bias_yaw_per_rad': 0.01,
        }])

    imu_noise = Node(
        package='robotica_praticas',
        executable='imu_noise',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'orientation_stddev': ParameterValue(
                LaunchConfiguration('imu_orientation_noise'),
                value_type=float),
        }])

    cmd_vel_relay = Node(
        package='robotica_praticas',
        executable='cmd_vel_relay',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'input_topic': '/cmd_vel',
            'output_topic': '/diff_drive_controller/cmd_vel_unstamped',
        }])

    scan_to_points = Node(
        package='robotica_praticas',
        executable='scan_to_points',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'scan_topic': '/scan',
            'points_topic': '/scan/points',
        }])

    gps_to_xyz = Node(
        package='robotica_praticas',
        executable='gps_to_xyz',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'datum_lat': 0.0,
            'datum_lon': 0.0,
            'datum_alt': 0.0,
        }])

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', PathJoinSubstitution(
            [pkg, 'rviz', LaunchConfiguration('rviz_config')])],
        parameters=[{'use_sim_time': True}])

    return LaunchDescription(args + [
        gazebo,
        robot_state_publisher,
        TimerAction(period=3.0, actions=[spawn_entity]),
        TimerAction(period=7.0, actions=[joint_state_broadcaster]),
        TimerAction(period=9.0, actions=[diff_drive_controller]),
        odom_bridge,
        cmd_vel_relay,
        imu_noise,
        scan_to_points,
        gps_to_xyz,
        rviz,
    ])
