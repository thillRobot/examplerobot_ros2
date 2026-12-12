"""Run the visual servoing demo (wrist and base cameras, no MoveIt needed). Start the simulation and put
a red bowl on the table first:

  ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py [robot:=aubo_i10]
  ros2 run examplerobot_gazebo spawn_modelnet.py bowl --color 0.8 0.05 0.05 --x 0.85 --y 0.15
  ros2 launch examplerobot_interface visual_servo.launch.py [robot:=aubo_i10] [language:=cpp]   # the same robot

language picks the node: python (scripts/visual_servo.py, the default) or cpp (src/visual_servo.cpp). They are
the same node, with the same topics and parameters.

Watch what the cameras see and find: ros2 run rqt_image_view rqt_image_view /visual_servo/debug_image
(the wrist camera) or /visual_servo/base_debug_image (the base camera). Both are also bridged to Gazebo:
pick them in the camera panels of the Gazebo window.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Where each robot starts: the tool look_distance in front of its base and look_height above the
# table, pointing down. examplerobot's reach is short, so it looks from closer and lower.
START = {
    'examplerobot': {'look_distance': 0.40, 'look_height': 0.25, 'hover_height': 0.20},
    'aubo_i10': {'look_distance': 0.55, 'look_height': 0.45, 'hover_height': 0.20},
}


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='examplerobot', choices=list(START)),
        DeclareLaunchArgument('language', default_value='python', choices=['python', 'cpp']),
        OpaqueFunction(function=nodes),
    ])


def nodes(context):
    robot = LaunchConfiguration('robot').perform(context)
    language = LaunchConfiguration('language').perform(context)
    demo = Node(
        package='examplerobot_interface',
        executable={'python': 'visual_servo.py', 'cpp': 'visual_servo'}[language],
        name='visual_servo',
        output='screen',
        emulate_tty=True,  # print its log as it comes, not in chunks
        parameters=[{'use_sim_time': True, **START[robot]}],
    )
    # ROS -> Gazebo: the debug images, so the camera panels in the Gazebo window can show them
    debug_images_to_gazebo = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='debug_image_bridge',
        arguments=['/visual_servo/debug_image@sensor_msgs/msg/Image]gz.msgs.Image',
                   '/visual_servo/base_debug_image@sensor_msgs/msg/Image]gz.msgs.Image'],
    )
    return [demo, debug_images_to_gazebo]
