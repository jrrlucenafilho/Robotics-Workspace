from glob import glob
from setuptools import setup

package_name = 'robotica_praticas'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/worlds', glob('worlds/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*')),
        ('share/' + package_name + '/models/robot_base',
         glob('models/robot_base/*')),
        ('share/' + package_name + '/maps', glob('maps/*')),
        ('share/' + package_name + '/scripts', glob('scripts/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ricardo',
    maintainer_email='jrrl@academico.com.br',
    description='Praticas de Robotica com robo diferencial no Gazebo Classic.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'figure8 = robotica_praticas.figure8:main',
            'pose_controller = robotica_praticas.pose_controller:main',
            'waypoint_follower = robotica_praticas.waypoint_follower:main',
            'odom_tf_bridge = robotica_praticas.odom_tf_bridge:main',
            'imu_noise = robotica_praticas.imu_noise:main',
            'gps_to_xyz = robotica_praticas.gps_to_xyz:main',
            'sensor_pose = robotica_praticas.sensor_pose:main',
            'scan_to_points = robotica_praticas.scan_to_points:main',
            'cmd_vel_relay = robotica_praticas.cmd_vel_relay:main',
            'sensor_csv = robotica_praticas.sensor_csv_logger:main',
            'state_csv = robotica_praticas.state_csv_logger:main',
        ],
    },
)
