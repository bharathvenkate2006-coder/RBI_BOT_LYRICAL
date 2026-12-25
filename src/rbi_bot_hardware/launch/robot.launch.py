"""UNTESTED ON HARDWARE. Everything that runs on the Raspberry Pi: boards, safety node, 2D lidar, camera, robot model.

On the laptop start next to it:  ros2 launch rbi_bot_hardware laptop.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('rbi_bot_hardware'), 'config', 'hardware.yaml')
    safety = os.path.join(get_package_share_directory('rbi_bot_base'), 'config', 'safety.yaml')
    model = os.path.join(get_package_share_directory('rbi_bot_description'), 'launch', 'description.launch.py')
    again = {'respawn': True, 'respawn_delay': 1.0, 'output': 'screen'}
    return LaunchDescription([
        DeclareLaunchArgument('sensors', default_value='true', description='false: only wheels, arm and safety'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(model), launch_arguments={'sensors': 'lidar2d'}.items()),
        Node(package='rbi_bot_hardware', executable='robot_driver.py', name='rbi_bot_driver', parameters=[config], **again),
        Node(package='rbi_bot_base', executable='safety_node.py', name='rbi_bot_safety', parameters=[safety], **again),
        Node(package='rplidar_ros', executable='rplidar_node', name='rbi_bot_lidar2d', parameters=[config],
             remappings=[('scan', '/scan_raw')], condition=IfCondition(LaunchConfiguration('sensors')), **again),
        Node(package='rbi_bot_hardware', executable='camera_driver.py', name='rbi_bot_camera', parameters=[config],
             condition=IfCondition(LaunchConfiguration('sensors')), **again),
    ])
