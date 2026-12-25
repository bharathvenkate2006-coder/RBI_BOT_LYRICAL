"""robot_state_publisher for rbi_bot. Used by the laptop simulation and later by the robot."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    path = os.path.join(get_package_share_directory('rbi_bot_description'), 'urdf', 'rbi_bot.urdf.xacro')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rear_camera', default_value='false', description='second depth camera looking back'),
        DeclareLaunchArgument('sensors', default_value='all', description='simulated: all, camera, lidar2d or lidar3d'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': ParameterValue(
                 Command(['xacro ', path, ' sensors:=', LaunchConfiguration('sensors'),
                          ' rear_camera:=', LaunchConfiguration('rear_camera')]), value_type=str),
                          'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                                         value_type=bool)}]),
    ])
