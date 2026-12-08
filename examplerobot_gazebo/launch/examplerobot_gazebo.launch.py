"""Start Gazebo, spawn examplerobot, and start its ros2_control controllers.

  ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py
  ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py gz_args:=-s   # headless
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description_dir = get_package_share_directory('examplerobot_description')
    gazebo_dir = get_package_share_directory('examplerobot_gazebo')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(description_dir, 'urdf', 'examplerobot.xacro')
    controllers_file = os.path.join(gazebo_dir, 'config', 'ros2_controllers.yaml')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' controllers_file:=', controllers_file]), value_type=str)

    args = [
        DeclareLaunchArgument('world', default_value=os.path.join(gazebo_dir, 'worlds', 'exampleworld.sdf')),
        DeclareLaunchArgument('gz_args', default_value='', description='extra gz sim args, e.g. -s for headless'),
        # Default spawn pose: the middle of the table, arm pointing away from the PC
        # (use z:=0.0 with world:=.../empty.sdf). The robot is fixed to the world at this pose.
        DeclareLaunchArgument('x', default_value='0.75'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='1.767'),
        DeclareLaunchArgument('yaw', default_value='1.5708'),
    ]

    # Let Gazebo resolve package://examplerobot_description/meshes/... in the URDF
    mesh_path = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(description_dir))

    gazebo = IncludeLaunchDescription(
        os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py'),
        launch_arguments={
            'gz_args': ['-r ', LaunchConfiguration('gz_args'), ' ', LaunchConfiguration('world')],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'examplerobot',
                   '-x', LaunchConfiguration('x'),
                   '-y', LaunchConfiguration('y'),
                   '-z', LaunchConfiguration('z'),
                   '-Y', LaunchConfiguration('yaw')],
    )

    # Gazebo -> ROS: the clock (so ROS nodes run on sim time) and the wrist camera
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                   '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                   '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'],
    )

    # The controller_manager is started by gz_ros2_control once the robot is spawned
    controllers = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', 'arm_controller', 'gripper_controller'],
    )

    return LaunchDescription(args + [
        mesh_path,
        gazebo,
        robot_state_publisher,
        spawn_robot,
        bridge,
        controllers,
    ])
