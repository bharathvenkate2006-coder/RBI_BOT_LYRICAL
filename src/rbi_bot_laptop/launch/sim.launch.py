"""rbi_bot in the Gazebo warehouse with the safety node. Headless unless gui:=true."""
import os
import sys
import tempfile

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, name, **arguments):
    path = os.path.join(get_package_share_directory(package), 'launch', name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=arguments.items())


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    laptop = get_package_share_directory('rbi_bot_laptop')
    warehouse = get_package_share_directory('rbi_bot_warehouse')
    sys.path.insert(0, os.path.join(get_package_prefix('rbi_bot_warehouse'), 'lib', 'rbi_bot_warehouse'))
    from warehouse_layout import START
    world, start = {'warehouse': (os.path.join(warehouse, 'worlds', 'warehouse.sdf'), START),
                    'test_floor': (os.path.join(laptop, 'worlds', 'test_floor.sdf'), (0.0, 0.0, 0.0))
                    }.get(arg('world'), (arg('world'), START))
    x, y, yaw = (arg(n) or str(v) for n, v in zip(('x', 'y', 'yaw'), start))
    sim_time = {'use_sim_time': True}
    bridge = os.path.join(laptop, 'config', 'bridge.yaml')
    if arg('sensors') == 'lidar2d':       # the RGB camera sends its pictures as JPEG as well, see below
        with open(bridge) as f:
            topics = [t for t in yaml.safe_load(f) if t['ros_topic_name'] != '/camera/color/image_raw']
        with tempfile.NamedTemporaryFile('w', suffix='.yaml', prefix='rbi_bot_bridge_', delete=False) as f:
            yaml.dump(topics, f)
        bridge = f.name
    actions = [
        include('ros_gz_sim', 'gz_sim.launch.py', gz_args=f'-r {world}' + ('' if arg('gui') == 'true' else ' -s')),
        include('rbi_bot_description', 'description.launch.py', use_sim_time='true', sensors=arg('sensors'),
                rear_camera=arg('rear_camera')),
        include('rbi_bot_base', 'state.launch.py', use_sim_time='true'),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'rbi_bot', '-topic', 'robot_description', '-x', x, '-y', y, '-z', '0.005', '-Y', yaw]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='rbi_bot_bridge', output='screen',
             parameters=[{'config_file': bridge}, sim_time]),
        # Gazebo keeps the last speed if this node dies; a restarted node sends zero at once.
        Node(package='rbi_bot_base', executable='safety_node.py', name='rbi_bot_safety', output='screen', respawn=True,
             parameters=[os.path.join(get_package_share_directory('rbi_bot_base'), 'config', 'safety.yaml')]),
        Node(package='rbi_bot_laptop', executable='sensor_noise.py', name='rbi_bot_sensor_noise', output='screen'),
        Node(package='rbi_bot_laptop', executable='collision_monitor.py', name='rbi_bot_collision_monitor',
             output='screen'),
    ]
    if arg('sensors') == 'lidar2d':
        # raw pictures are too big for Wi-Fi, and get lost even inside one busy computer
        actions.append(Node(package='ros_gz_image', executable='image_bridge', name='rbi_bot_camera_bridge', output='screen',
                            arguments=['/sim/camera/image'], parameters=[sim_time],
                            remappings=[('/sim/camera/image', '/camera/color/image_raw'),
                                        ('/sim/camera/image/compressed', '/camera/color/image_raw/compressed')]))
    if arg('traffic') == 'true' and arg('world') != 'test_floor':
        actions.append(include('rbi_bot_warehouse', 'traffic.launch.py'))
    if arg('rviz') == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', output='screen', parameters=[sim_time],
                            arguments=['-d', os.path.join(laptop, 'config', 'rbi_bot.rviz')]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='warehouse', description='warehouse, test_floor or an SDF file'),
        DeclareLaunchArgument('traffic', default_value='true', description='moving forklift, AMR and tugger'),
        DeclareLaunchArgument('sensors', default_value='all', description='all, camera, lidar2d or lidar3d'),
        DeclareLaunchArgument('rear_camera', default_value='false', description='second depth camera looking back'),
        DeclareLaunchArgument('gui', default_value='false', description='open the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='false', description='open RViz'),
        DeclareLaunchArgument('x', default_value='', description='start position; empty: charging area'),
        DeclareLaunchArgument('y', default_value=''),
        DeclareLaunchArgument('yaw', default_value='', description='radians'),
        *[AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(get_package_share_directory(p)))
          for p in ('rbi_bot_description', 'rbi_bot_warehouse')],
        OpaqueFunction(function=setup),
    ])
