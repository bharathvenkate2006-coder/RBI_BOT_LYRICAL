"""Nav2 for rbi_bot. Started by the mapping systems with their own obstacle sources: sensors:=<yaml file>."""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NODES = [('nav2_controller', 'controller_server'), ('nav2_planner', 'planner_server'), ('nav2_behaviors', 'behavior_server'),
         ('nav2_bt_navigator', 'bt_navigator'), ('nav2_velocity_smoother', 'velocity_smoother')]


class Plain(yaml.SafeDumper):
    def ignore_aliases(self, data):     # ROS cannot read YAML references
        return True


def merge(a, b):
    for k, v in b.items():
        a[k] = merge(a[k], v) if isinstance(v, dict) and isinstance(a.get(k), dict) else v
    return a


def setup(context):
    share = get_package_share_directory('rbi_bot_navigation')
    with open(os.path.join(share, 'config', 'nav2.yaml')) as f:
        params = yaml.safe_load(f)
    with open(LaunchConfiguration('sensors').perform(context)) as f:
        params = merge(params, yaml.safe_load(f))
    params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = os.path.join(share, 'behavior_trees', 'navigate.xml')
    # for every node, also the costmaps, which live inside their servers
    params['/**'] = {'ros__parameters': {'use_sim_time': LaunchConfiguration('use_sim_time').perform(context) == 'true'}}
    with tempfile.NamedTemporaryFile('w', suffix='.yaml', prefix='rbi_bot_nav2_', delete=False) as f:
        yaml.dump(params, f, Dumper=Plain)
    to_smoother = {'controller_server': [('cmd_vel', 'cmd_vel_nav')], 'behavior_server': [('cmd_vel', 'cmd_vel_nav')],
                   'velocity_smoother': [('cmd_vel', 'cmd_vel_safe'), ('cmd_vel_smoothed', 'cmd_vel')]}
    actions = [Node(package=p, executable=n, name=n, output='screen', parameters=[f.name],
                    remappings=to_smoother.get(n, [])) for p, n in NODES]
    actions.append(Node(package='rbi_bot_navigation', executable='dodge.py', name='rbi_bot_vehicle_guard', output='screen',
                        parameters=[f.name]))
    actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='rbi_bot_nav2_manager', output='screen',
                        parameters=[f.name, {'autostart': True, 'bond_timeout': 10.0, 'node_names': [n for _, n in NODES]}]))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('sensors', description='YAML file with the obstacle sources'),
                              DeclareLaunchArgument('use_sim_time', default_value='false'), OpaqueFunction(function=setup)])
