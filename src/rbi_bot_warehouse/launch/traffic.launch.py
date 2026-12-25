"""Moving vehicles for the warehouse world: spawns them, bridges their topics and drives them."""
import os
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('rbi_bot_warehouse')
    sys.path.insert(0, os.path.join(get_package_prefix('rbi_bot_warehouse'), 'lib', 'rbi_bot_warehouse'))
    from warehouse_layout import VEHICLES, Route
    poses = {}
    for name, cfg in VEHICLES.items():
        route = Route(cfg['route'], cfg['radius'])
        poses[name] = route.pose(cfg['start'])
        if 'trailer' in cfg:
            poses[name + '_cart'] = route.pose(cfg['start'] - cfg['trailer'][0])
    odometry, twist = 'nav_msgs/msg/Odometry[gz.msgs.Odometry', 'geometry_msgs/msg/Twist]gz.msgs.Twist'
    return LaunchDescription([
        *[Node(package='ros_gz_sim', executable='create', name=f'create_{n}', output='screen',
               arguments=['-name', n, '-file', os.path.join(share, 'models', n + '.sdf'),
                          '-x', f'{x:.3f}', '-y', f'{y:.3f}', '-z', '0.02', '-Y', f'{yaw:.4f}'])
          for n, (x, y, yaw) in poses.items()],
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='warehouse_traffic_bridge', output='screen',
             arguments=[a for n in poses for a in (f'/traffic/{n}/pose@{odometry}', f'/traffic/{n}/cmd_vel@{twist}')]),
        Node(package='rbi_bot_warehouse', executable='traffic_node.py', name='warehouse_traffic', output='screen',
             respawn=True),
    ])
