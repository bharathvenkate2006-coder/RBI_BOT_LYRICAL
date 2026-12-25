"""UNTESTED ON HARDWARE. Laptop side of the real robot: odometry and sensor preparation. Start mapping or the arm next to it:

ros2 launch rbi_bot_mapping_lidar2d mapping_lidar2d.launch.py use_sim_time:=false
ros2 launch rbi_bot_arm arm.launch.py use_sim_time:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    path = os.path.join(get_package_share_directory('rbi_bot_base'), 'launch', 'state.launch.py')
    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments={'use_sim_time': 'false'}.items())])
