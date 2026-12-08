"""Run moveit_servo's servo_node and the servo demo. Start the simulation and MoveIt first:

  ros2 launch examplerobot_moveit_config moveit_gazebo.launch.py
  ros2 launch examplerobot_interface examplerobot_interface_servo.launch.py
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder('examplerobot', package_name='examplerobot_moveit_config')
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )
    robot_params = [
        moveit_config.robot_description,
        moveit_config.robot_description_semantic,
        moveit_config.robot_description_kinematics,
        {'use_sim_time': True},
    ]

    servo_yaml = os.path.join(get_package_share_directory('examplerobot_interface'), 'config', 'examplerobot_servo.yaml')
    with open(servo_yaml) as f:
        servo_params = {'moveit_servo': yaml.safe_load(f)}

    servo_node = Node(
        package='moveit_servo',
        executable='servo_node',
        name='servo_node',
        output='screen',
        parameters=robot_params + [servo_params],
    )

    demo = Node(
        package='examplerobot_interface',
        executable='examplerobot_interface_servo',
        output='screen',
        parameters=robot_params,
    )
    return LaunchDescription([servo_node, demo])
