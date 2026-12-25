"""Mapping system 2: 2D lidar and a normal RGB camera (no depth). Laptop side. With sim:=true it also starts the simulation.

New map:       ros2 launch rbi_bot_mapping_lidar2d mapping_lidar2d.launch.py sim:=true map:=my_map
Use that map:  the same with localization:=true, rbi_bot standing where the map was started,
               or somewhere else with map_x, map_y, map_yaw (metres and radians from that place)
Files: ~/rbi_bot_ws/maps/lidar2d/<map>.*, saved every 10 s. An earlier map with the same name is kept, with date and time.
Real robot: needs /scan_raw, /camera/color/image_raw/compressed, /camera/color/camera_info (calibrated), /wheel_odom and /imu/raw.
"""
import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

FILES = ('.posegraph', '.data', '.pgm', '.yaml', '_low.npz')


def include(package, name, **arguments):
    path = os.path.join(get_package_share_directory(package), 'launch', name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=arguments.items())


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    config = os.path.join(get_package_share_directory('rbi_bot_mapping_lidar2d'), 'config')
    folder = os.path.expanduser(arg('map_folder'))
    os.makedirs(folder, exist_ok=True)
    file = os.path.join(folder, arg('map'))
    known = arg('localization') == 'true'
    if known and not all(os.path.exists(file + e) for e in ('.posegraph', '.data')):
        raise RuntimeError(f'There is no complete map {file}')
    kept = None
    if not known and any(os.path.exists(file + e) for e in FILES):      # a new map must not delete an old one
        kept = f"{file}_{time.strftime('%Y-%m-%d_%H-%M-%S')}"
        for e in FILES:
            if os.path.exists(file + e):
                os.rename(file + e, kept + e)
    clock = {'use_sim_time': arg('use_sim_time') == 'true'}
    mode = {'mode': 'mapping'}
    if known:
        mode = {'mode': 'localization', 'map_file_name': file, 'scan_buffer_size': 5,
                'map_start_pose': [float(arg(n)) for n in ('map_x', 'map_y', 'map_yaw')]}
    actions = [
        Node(package='rbi_bot_mapping_lidar2d', executable='moving_lidar2d.py', name='rbi_bot_moving_lidar2d', output='screen',
             parameters=[clock]),
        Node(package='rbi_bot_mapping_lidar2d', executable='low_obstacles.py', name='rbi_bot_low_obstacles', output='screen',
             parameters=[clock]),
        Node(package='rbi_bot_mapping_lidar2d', executable='map_merger.py', name='rbi_bot_map_merger', output='screen',
             parameters=[clock, {'file': file, 'localization': known}]),
        Node(package='slam_toolbox', executable='localization_slam_toolbox_node' if known else 'async_slam_toolbox_node',
             name='slam_toolbox', output='screen', parameters=[os.path.join(config, 'slam.yaml'), clock, mode, {'use_lifecycle_manager': True}],
             remappings=[('/map', '/map_lidar'), ('/map_metadata', '/map_lidar_metadata')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='rbi_bot_slam_manager', output='screen',
             parameters=[clock, {'autostart': True, 'bond_timeout': 10.0, 'node_names': ['slam_toolbox']}]),
        include('rbi_bot_navigation', 'nav2.launch.py', use_sim_time=arg('use_sim_time'),
                sensors=os.path.join(config, 'nav2_sensors.yaml')),
    ]
    if kept:
        actions.append(LogInfo(msg=f'The earlier map was kept as {kept}'))
    if arg('sim') == 'true':
        actions.append(include('rbi_bot_laptop', 'sim.launch.py', sensors='lidar2d',
                               **{n: arg(n) for n in ('gui', 'rviz', 'traffic', 'x', 'y', 'yaw')}))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='warehouse', description='name of the map'),
        DeclareLaunchArgument('map_folder', default_value='~/rbi_bot_ws/maps/lidar2d'),
        DeclareLaunchArgument('localization', default_value='false', description='true: use the saved map, do not change it'),
        *[DeclareLaunchArgument(n, default_value='0.0', description='with localization: where rbi_bot stands in the map')
          for n in ('map_x', 'map_y', 'map_yaw')],
        DeclareLaunchArgument('use_sim_time', default_value='true', description='false on the real robot'),
        DeclareLaunchArgument('sim', default_value='false', description='also start the simulation'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('traffic', default_value='true'),
        *[DeclareLaunchArgument(n, default_value='', description='simulated start position; empty: charging area')
          for n in ('x', 'y', 'yaw')],
        OpaqueFunction(function=setup),
    ])
