"""Arm and gripper of rbi_bot with ros2_control and MoveIt. Laptop side.

ros2 launch rbi_bot_arm arm.launch.py                       beside a running simulation
ros2 launch rbi_bot_arm arm.launch.py sim:=true             also starts the simulation (empty test floor)
ros2 launch rbi_bot_arm arm.launch.py use_sim_time:=false   real robot (UNTESTED); needs /joint_states and the safety node there
"""
import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    share = get_package_share_directory('rbi_bot_arm')
    model = xacro.process_file(os.path.join(share, 'urdf', 'rbi_bot_arm.urdf.xacro'), mappings={'sensors': arg('sensors')}).toxml()
    with open(os.path.join(share, 'config', 'rbi_bot.srdf')) as f:
        semantic = f.read()
    with open(os.path.join(share, 'config', 'moveit.yaml')) as f:
        moveit = yaml.safe_load(f)
    clock = {'use_sim_time': arg('use_sim_time') == 'true'}
    # ros2_control reads the model from a topic; the normal /robot_description does not have the ros2_control part
    topic = '/rbi_bot_arm/robot_description'
    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', name='rbi_bot_arm_model', output='screen',
             parameters=[{'robot_description': model}, clock],
             remappings=[('robot_description', topic), ('joint_states', '/rbi_bot_arm/not_used'), ('/tf', '/rbi_bot_arm/tf_not_used'),
                         ('/tf_static', '/rbi_bot_arm/tf_static_not_used')]),
        Node(package='controller_manager', executable='ros2_control_node', output='screen',
             parameters=[os.path.join(share, 'config', 'controllers.yaml'), clock],
             remappings=[('~/robot_description', topic), ('robot_description', topic)]),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['arm_controller', 'gripper_controller', '--controller-manager-timeout', '120']),
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=[{'robot_description': model, 'robot_description_semantic': semantic}, moveit, clock]),
    ]
    if arg('sim') == 'true':
        path = os.path.join(get_package_share_directory('rbi_bot_laptop'), 'launch', 'sim.launch.py')
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments={
            n: arg(n) for n in ('sensors', 'world', 'traffic', 'gui')}.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', description='false on the real robot'),
        DeclareLaunchArgument('sim', default_value='false', description='also start the simulation'),
        DeclareLaunchArgument('sensors', default_value='lidar2d'),
        DeclareLaunchArgument('world', default_value='test_floor'),
        DeclareLaunchArgument('traffic', default_value='false'),
        DeclareLaunchArgument('gui', default_value='false'),
        OpaqueFunction(function=setup),
    ])
