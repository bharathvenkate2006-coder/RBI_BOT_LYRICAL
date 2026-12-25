"""rbi_bot makes the map by itself and comes back. Laptop side.

Simulation:  ros2 launch rbi_bot_exploration explore.launch.py sim:=true
Real robot:  ros2 launch rbi_bot_exploration explore.launch.py use_sim_time:=false      (UNTESTED)
system: lidar2d (2D lidar + RGB camera, the real rbi_bot), camera or lidar3d. All other arguments are those of the mapping system,
for example map:=my_map, traffic:=false, gui:=true, rviz:=true.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULTS = {'map': 'warehouse', 'sim': 'false', 'use_sim_time': 'true', 'gui': 'false', 'rviz': 'false', 'traffic': 'true', 'x': '', 'y': '', 'yaw': ''}


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    system = arg('system')
    folder = os.path.expanduser(arg('map_folder') or f'~/rbi_bot_ws/maps/{system}')
    # only system lidar2d saves while it runs; the others write their map when the launch is stopped
    file = os.path.join(folder, arg('map') + '_low.npz') if system == 'lidar2d' else ''
    path = os.path.join(get_package_share_directory(f'rbi_bot_mapping_{system}'), 'launch', f'mapping_{system}.launch.py')
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments={**{n: arg(n) for n in DEFAULTS}, 'map_folder': folder}.items()),
        Node(package='rbi_bot_exploration', executable='explore.py', name='rbi_bot_explorer', output='screen', respawn=True, respawn_delay=2.0,
             parameters=[{'use_sim_time': arg('use_sim_time') == 'true', 'max_time': float(arg('max_time')), 'map_file': file}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('system', default_value='lidar2d', description='lidar2d, camera or lidar3d'),
        DeclareLaunchArgument('map_folder', default_value='', description='empty: ~/rbi_bot_ws/maps/<system>'),
        DeclareLaunchArgument('max_time', default_value='1500.0', description='seconds, then rbi_bot drives home'),
        *[DeclareLaunchArgument(n, default_value=v) for n, v in DEFAULTS.items()],
        OpaqueFunction(function=setup),
    ])
