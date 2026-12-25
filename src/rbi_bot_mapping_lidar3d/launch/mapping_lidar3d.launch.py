"""Mapping system 3: 3D lidar only. Laptop side. With sim:=true it also starts the simulation.

New map:       ros2 launch rbi_bot_mapping_lidar3d mapping_lidar3d.launch.py sim:=true map:=my_map
Use that map:  the same with localization:=true. The robot must stand where the map was started,
               or give its place on the map: map_x:=... map_y:=... map_yaw:=... (a lidar cannot tell two equal aisles apart)
The map is written to ~/rbi_bot_ws/maps/lidar3d/<map>.db when the launch is stopped.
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
    config = os.path.join(get_package_share_directory('rbi_bot_mapping_lidar3d'), 'config')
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
    if known:
        mode['RGBD/StartAtOrigin'] = 'true'
        place = [float(arg(n)) for n in ('map_x', 'map_y', 'map_yaw')]
        if any(place):
            mode['initial_pose'] = f'{place[0]} {place[1]} 0 0 0 {place[2]}'
    actions = [
        Node(package='rbi_bot_mapping_lidar3d', executable='moving_lidar3d.py', name='rbi_bot_moving_lidar3d', output='screen',
             parameters=[clock]),
        Node(package='rtabmap_slam', executable='rtabmap', name='rtabmap', output='screen',
             arguments=[] if known else ['-d'],     # -d: start a new map
             parameters=[os.path.join(config, 'rtabmap.yaml'), clock, mode,
                         {'frame_id': 'base_footprint', 'odom_frame_id': 'odom', 'map_frame_id': 'map', 'database_path': database}],
             remappings=[('scan_cloud', '/lidar3d/points_static')]),
        include('rbi_bot_navigation', 'nav2.launch.py', use_sim_time=arg('use_sim_time'),
                sensors=os.path.join(config, 'nav2_sensors.yaml')),
    ]
    if kept:
        actions.append(LogInfo(msg=f'The earlier map was kept as {kept}'))
    if arg('sim') == 'true':
        actions.append(include('rbi_bot_laptop', 'sim.launch.py', sensors='lidar3d',
                               **{n: arg(n) for n in ('gui', 'rviz', 'traffic', 'x', 'y', 'yaw')}))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='warehouse', description='name of the map'),
        DeclareLaunchArgument('map_folder', default_value='~/rbi_bot_ws/maps/lidar3d'),
        DeclareLaunchArgument('localization', default_value='false', description='true: use the saved map, do not change it'),
        *[DeclareLaunchArgument(n, default_value='0.0', description='place of the robot on the saved map (m, rad)')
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
