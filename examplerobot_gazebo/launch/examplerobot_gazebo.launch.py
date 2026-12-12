"""Start Gazebo, spawn the robot, and start its ros2_control controllers.

  ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py
  ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py robot:=aubo_i10   # the AUBO i10 instead
  ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py robot:=aubo_i10 tool:=torch   # with a welding torch
  ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py gz_args:=-s       # headless
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# robot:=<name> -> (xacro in examplerobot_description/urdf, controllers yaml in config/).
# Every robot has the same controllers (arm_controller, gripper_controller) and the same gripper.
ROBOTS = {
    'examplerobot': ('examplerobot.xacro', 'ros2_controllers.yaml'),
    'aubo_i10': ('aubo_i10.xacro', 'ros2_controllers_aubo_i10.yaml'),
}


def generate_launch_description():
    description_dir = get_package_share_directory('examplerobot_description')
    gazebo_dir = get_package_share_directory('examplerobot_gazebo')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')

    args = [
        DeclareLaunchArgument('robot', default_value='examplerobot', choices=list(ROBOTS)),
        DeclareLaunchArgument('tool', default_value='gripper', choices=['gripper', 'torch'],
                              description='torch: a welding torch in place of the gripper (aubo_i10 only)'),
        DeclareLaunchArgument('world', default_value=os.path.join(gazebo_dir, 'worlds', 'exampleworld.sdf')),
        DeclareLaunchArgument('gz_args', default_value='', description='extra gz sim args, e.g. -s for headless'),
        # Default spawn pose: the middle of the table's back edge (the far edge in the default GUI
        # view), 0.2 m in, with the robot's +x pointing at the table centre (use z:=0.0 with
        # world:=.../empty.sdf). The robot is fixed to the world at this pose. MoveIt's planning
        # scene (examplerobot_moveit_config/config/exampleworld.scene) assumes this pose.
        DeclareLaunchArgument('x', default_value='1.30'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='1.767'),
        DeclareLaunchArgument('yaw', default_value='3.14159'),
    ]

    # Let Gazebo resolve package://examplerobot_description/meshes/... in the URDF
    mesh_path = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(description_dir))
    # ... and model://weld_part_NNN (the weld part library, models/; spawn them with spawn_weld_parts.py)
    models_path = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(gazebo_dir, 'models'))

    # The GUI layout: Gazebo's default, plus the wrist and base camera views (config/gui.config)
    gui_config = os.path.join(gazebo_dir, 'config', 'gui.config')
    gazebo = IncludeLaunchDescription(
        os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py'),
        launch_arguments={
            'gz_args': ['-r --gui-config ', gui_config, ' ', LaunchConfiguration('gz_args'), ' ',
                        LaunchConfiguration('world')],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    def robot_nodes(context):
        robot = LaunchConfiguration('robot').perform(context)
        xacro_name, controllers_name = ROBOTS[robot]
        xacro_file = os.path.join(description_dir, 'urdf', xacro_name)
        controllers_file = os.path.join(gazebo_dir, 'config', controllers_name)
        tool = LaunchConfiguration('tool').perform(context)
        if tool == 'torch' and robot != 'aubo_i10':
            raise RuntimeError('tool:=torch is only on robot:=aubo_i10')
        robot_description = ParameterValue(
            Command(['xacro ', xacro_file, ' controllers_file:=', controllers_file, ' tool:=', tool]), value_type=str)

        robot_state_publisher = Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        )

        spawn_robot = Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-topic', 'robot_description', '-name', robot,
                       '-x', LaunchConfiguration('x'),
                       '-y', LaunchConfiguration('y'),
                       '-z', LaunchConfiguration('z'),
                       '-Y', LaunchConfiguration('yaw')],
        )
        # The controller_manager is started by gz_ros2_control once the robot is spawned
        controllers = Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster', 'arm_controller'] + (['gripper_controller'] if tool == 'gripper' else []),
        )
        return [robot_state_publisher, spawn_robot, controllers]

    # Gazebo -> ROS: the clock (so ROS nodes run on sim time), the wrist camera and the base camera
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                   '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                   '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                   '/base_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                   '/base_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'],
    )

    return LaunchDescription(args + [
        mesh_path,
        models_path,
        gazebo,
        OpaqueFunction(function=robot_nodes),
        bridge,
    ])
