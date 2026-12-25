"""Mapping system 1: RGB-D camera only. Laptop side. With sim:=true it also starts the simulation.

New map:       ros2 launch rbi_bot_mapping_camera mapping_camera.launch.py sim:=true map:=my_map
Use that map:  the same with localization:=true
The map is written to ~/rbi_bot_ws/maps/camera/<map>.db when the launch is stopped.
An earlier map with the same name is kept, with date and time in its name.
"""
import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, name, **arguments):
    path = os.path.join(get_package_share_directory(package), 'launch', name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=arguments.items())


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    config = os.path.join(get_package_share_directory('rbi_bot_mapping_camera'), 'config')
    folder = os.path.expanduser(arg('map_folder'))
    os.makedirs(folder, exist_ok=True)
    database = os.path.join(folder, arg('map') + '.db')
    known = arg('localization') == 'true'
    if known and not os.path.exists(database):
        raise RuntimeError(f'There is no map {database}')
    kept = None
    if not known and os.path.exists(database):      # a new map must not delete an old one
        kept = os.path.join(folder, f"{arg('map')}_{time.strftime('%Y-%m-%d_%H-%M-%S')}.db")
        os.rename(database, kept)
    clock = {'use_sim_time': arg('use_sim_time') == 'true'}
    mode = {'Mem/IncrementalMemory': 'false' if known else 'true', 'Mem/InitWMWithAllNodes': 'true' if known else 'false'}
    actions = [
        Node(package='rbi_bot_navigation', executable='moving_camera.py', name='rbi_bot_moving_camera', output='screen',
             parameters=[clock]),
        Node(package='rtabmap_util', executable='point_cloud_xyz', name='rbi_bot_camera_points', output='screen',
             parameters=[clock, {'decimation': 4, 'voxel_size': 0.05, 'min_depth': 0.3, 'max_depth': 7.0, 'approx_sync': True}],
             remappings=[('depth/image', '/camera/depth/image_raw'), ('depth/camera_info', '/camera/color/camera_info'),
                         ('cloud', '/camera/points')]),
        Node(package='rtabmap_slam', executable='rtabmap', name='rtabmap', output='screen',
             arguments=[] if known else ['-d'],     # -d: start a new map
             parameters=[os.path.join(config, 'rtabmap.yaml'), clock, mode,
                         {'frame_id': 'base_footprint', 'odom_frame_id': 'odom', 'map_frame_id': 'map', 'database_path': database}],
             remappings=[('rgb/image', '/camera/color/image_raw'), ('depth/image', '/camera/depth/image_static'),
                         ('rgb/camera_info', '/camera/color/camera_info')]),
        include('rbi_bot_navigation', 'nav2.launch.py', use_sim_time=arg('use_sim_time'),
                sensors=os.path.join(config, 'nav2_sensors.yaml')),
    ]
    if kept:
        actions.append(LogInfo(msg=f'The earlier map was kept as {kept}'))
    if arg('rear_camera') == 'true':
        actions.append(Node(package='rtabmap_util', executable='point_cloud_xyz', name='rbi_bot_camera_rear_points', output='screen',
                            parameters=[clock, {'decimation': 2, 'voxel_size': 0.05, 'min_depth': 0.3, 'max_depth': 7.0, 'approx_sync': True}],
                            remappings=[('depth/image', '/camera_rear/depth/image_raw'),
                                        ('depth/camera_info', '/camera_rear/depth/camera_info'), ('cloud', '/camera_rear/points')]))
    if arg('sim') == 'true':
        actions.append(include('rbi_bot_laptop', 'sim.launch.py', sensors='camera',
                               **{n: arg(n) for n in ('gui', 'rviz', 'traffic', 'rear_camera', 'x', 'y', 'yaw')}))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='warehouse', description='name of the map'),
        DeclareLaunchArgument('map_folder', default_value='~/rbi_bot_ws/maps/camera'),
        DeclareLaunchArgument('localization', default_value='false', description='true: use the saved map, do not change it'),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='false on the real robot'),
        DeclareLaunchArgument('sim', default_value='false', description='also start the simulation'),
        DeclareLaunchArgument('rear_camera', default_value='false', description='second depth camera looking back'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('traffic', default_value='true'),
        *[DeclareLaunchArgument(n, default_value='', description='simulated start position; empty: charging area')
          for n in ('x', 'y', 'yaw')],
        OpaqueFunction(function=setup),
    ])
