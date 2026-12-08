"""Gazebo simulation + MoveIt (move_group) + RViz for examplerobot.

  ros2 launch examplerobot_moveit_config moveit_gazebo.launch.py
  ros2 launch examplerobot_moveit_config moveit_gazebo.launch.py gz_args:=-s rviz:=false   # headless
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessIO
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    # Reads the URDF/SRDF locations from .setup_assistant and the yaml files in config/
    moveit_config = (
        MoveItConfigsBuilder('examplerobot', package_name='examplerobot_moveit_config')
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )
    config_dir = os.path.join(get_package_share_directory('examplerobot_moveit_config'), 'config')
    sim_time = {'use_sim_time': True}

    args = [
        DeclareLaunchArgument('gz_args', default_value='', description='extra gz sim args, e.g. -s for headless'),
        DeclareLaunchArgument('rviz', default_value='true'),
    ]

    # Gazebo with the robot on the table and its controllers running
    gazebo = IncludeLaunchDescription(
        os.path.join(get_package_share_directory('examplerobot_gazebo'), 'launch', 'examplerobot_gazebo.launch.py'),
        launch_arguments={'gz_args': LaunchConfiguration('gz_args')}.items(),
    )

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

    # Put the table and PC from the Gazebo world into MoveIt's planning scene, so plans avoid them.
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

    return LaunchDescription(args + [gazebo, world_tf, move_group, scene_when_ready, rviz])
