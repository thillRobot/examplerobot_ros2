"""Run moveit_servo's servo_node and the servo demo. Start the simulation and MoveIt first:

  ros2 launch examplerobot_moveit_config moveit_gazebo.launch.py [robot:=aubo_i10]
  ros2 launch examplerobot_interface examplerobot_interface_servo.launch.py [robot:=aubo_i10]   # the same robot
"""
import os
import sys

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.join(get_package_share_directory('examplerobot_moveit_config'), 'launch'))
from robots import ROBOTS, moveit_config as make_moveit_config  # noqa: E402


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='examplerobot', choices=list(ROBOTS)),
        OpaqueFunction(function=nodes),
    ])


def nodes(context):
    robot = LaunchConfiguration('robot').perform(context)
    moveit_config = make_moveit_config(robot)
    robot_params = [
        moveit_config.robot_description,
        moveit_config.robot_description_semantic,
        moveit_config.robot_description_kinematics,
        {'use_sim_time': True},
    ]

    servo_yaml = os.path.join(get_package_share_directory('examplerobot_interface'), 'config', 'examplerobot_servo.yaml')
    with open(servo_yaml) as f:
        servo_params = yaml.safe_load(f)
    servo_params['move_group_name'] = ROBOTS[robot]['arm_group']

    servo_node = Node(
        package='moveit_servo',
        executable='servo_node',
        name='servo_node',
        output='screen',
        parameters=robot_params + [{'moveit_servo': servo_params}],
    )

    demo = Node(
        package='examplerobot_interface',
        executable='examplerobot_interface_servo',
        output='screen',
        parameters=robot_params + [{'arm_group': ROBOTS[robot]['arm_group'], 'jog_joint': ROBOTS[robot]['jog_joint']}],
    )
    return [servo_node, demo]
