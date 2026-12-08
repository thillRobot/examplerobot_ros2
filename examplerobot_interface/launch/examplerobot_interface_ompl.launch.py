"""Run the MoveGroupInterface demo. Start the simulation and MoveIt first:

  ros2 launch examplerobot_moveit_config moveit_gazebo.launch.py
  ros2 launch examplerobot_interface examplerobot_interface_ompl.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder('examplerobot', package_name='examplerobot_moveit_config')
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )

    demo = Node(
        package='examplerobot_interface',
        executable='examplerobot_interface_ompl',
        output='screen',
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            {'use_sim_time': True},
        ],
    )
    return LaunchDescription([demo])
