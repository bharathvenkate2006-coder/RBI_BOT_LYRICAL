"""Odometry and sensor preparation for rbi_bot, the same in simulation and on the real robot.

Needs from the drivers or the simulation: /wheel_odom, /imu/raw, /scan_raw, /lidar3d/points_raw.
Gives: /odom, TF odom -> base_footprint, /imu/data with orientation, /scan, /lidar3d/points.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('rbi_bot_base'), 'config')
    time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='rbi_bot_base', executable='gyro_calibration.py', name='rbi_bot_gyro_calibration', output='screen'),
        Node(package='rbi_bot_base', executable='lidar_filter.py', name='rbi_bot_lidar_filter', output='screen'),
        Node(package='imu_filter_madgwick', executable='imu_filter_madgwick_node', name='rbi_bot_imu_filter', output='screen',
             parameters=[{'use_mag': False, 'publish_tf': False, 'world_frame': 'enu', 'gain': 0.02}, time],
             remappings=[('/tf', '/imu/tf_not_used')]),   # it opens /tf even when told not to publish
        Node(package='rbi_bot_base', executable='ekf_guard.py', name='rbi_bot_ekf', output='screen',
             parameters=[os.path.join(config, 'ekf.yaml'), time], remappings=[('odometry/filtered', '/odom')]),
    ])
