"""Gazebo simulation + MoveIt (move_group) + RViz.

  ros2 launch examplerobot_moveit_config moveit_gazebo.launch.py
  ros2 launch examplerobot_moveit_config moveit_gazebo.launch.py robot:=aubo_i10           # the AUBO i10
  ros2 launch examplerobot_moveit_config moveit_gazebo.launch.py gz_args:=-s rviz:=false   # headless
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessIO
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from robots import ROBOTS, moveit_config as make_moveit_config  # noqa: E402


def generate_launch_description():
    args = [
        DeclareLaunchArgument('robot', default_value='examplerobot', choices=list(ROBOTS)),
        DeclareLaunchArgument('gz_args', default_value='', description='extra gz sim args, e.g. -s for headless'),
        DeclareLaunchArgument('rviz', default_value='true'),
    ]

    # Gazebo with the robot on the table and its controllers running
    gazebo = IncludeLaunchDescription(
        os.path.join(get_package_share_directory('examplerobot_gazebo'), 'launch', 'examplerobot_gazebo.launch.py'),
        launch_arguments={'robot': LaunchConfiguration('robot'), 'gz_args': LaunchConfiguration('gz_args')}.items(),
    )
    return LaunchDescription(args + [gazebo, OpaqueFunction(function=moveit_nodes)])


def moveit_nodes(context):
    moveit_config = make_moveit_config(LaunchConfiguration('robot').perform(context))
    config_dir = os.path.join(get_package_share_directory('examplerobot_moveit_config'), 'config')
    sim_time = {'use_sim_time': True}

    # MoveIt plans in the 'world' frame of the SRDF virtual joint, which is at the robot base
    world_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--frame-id', 'world', '--child-frame-id', 'base_link'],
    )

    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[moveit_config.to_dict(), sim_time],
    )

    # Put the table (and the floor) from the Gazebo world into MoveIt's planning scene, so plans avoid them.
    # Started once move_group is ready (see below); it publishes once and exits.
    scene = Node(
        package='moveit_ros_planning',
        executable='moveit_publish_scene_from_text',
        arguments=['--scene', os.path.join(config_dir, 'exampleworld.scene')],
        parameters=[moveit_config.robot_description, moveit_config.robot_description_semantic, sim_time],
    )

    def start_scene_when_ready(event):
        if b'You can start planning now' in event.text:
            return scene

    scene_when_ready = RegisterEventHandler(OnProcessIO(
        target_action=move_group, on_stdout=start_scene_when_ready, on_stderr=start_scene_when_ready))

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(config_dir, 'moveit.rviz')],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            sim_time,
        ],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return [world_tf, move_group, scene_when_ready, rviz]
