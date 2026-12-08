"""Run the MoveGroupInterface demo. Start the simulation and MoveIt first:

  ros2 launch examplerobot_moveit_config moveit_gazebo.launch.py [robot:=aubo_i10]
  ros2 launch examplerobot_interface examplerobot_interface_ompl.launch.py [robot:=aubo_i10]   # the same robot
"""
import os
import sys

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

    demo = Node(
        package='examplerobot_interface',
        executable='examplerobot_interface_ompl',
        output='screen',
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            {'use_sim_time': True, 'arm_group': ROBOTS[robot]['arm_group'], 'target': ROBOTS[robot]['demo_target'],
             'target_rpy': ROBOTS[robot]['demo_rpy']},
        ],
    )
    return [demo]
