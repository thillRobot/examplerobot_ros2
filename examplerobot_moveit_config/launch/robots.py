"""The robots the launch files can run (robot:=<name>), and their MoveIt configuration.

Imported by moveit_gazebo.launch.py here and by the examplerobot_interface launch files:

  sys.path.insert(0, os.path.join(get_package_share_directory('examplerobot_moveit_config'), 'launch'))
  from robots import ROBOTS, moveit_config

Every robot has the examplerobot gripper and wrist camera, the controllers arm_controller and
gripper_controller, the 'gripper' group with the 'open' and 'closed' states, an 'end_effector'
frame, and a 'pose_00' state of its arm group. Shared by all: config/kinematics.yaml,
config/joint_limits.yaml and config/ompl_planning.yaml (they have entries for each robot).
"""
import os

from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

ROBOTS = {
    # name: SRDF, MoveIt controllers, arm planning group, a joint for the servo demo's joint jog,
    # and the OMPL demo's pose goal (base frame: position, roll-pitch-yaw; it then moves 0.25 m down)
    'examplerobot': {
        'srdf': 'config/examplerobot.srdf',
        'controllers': 'config/moveit_controllers.yaml',
        'arm_group': 'examplerobot_arm',
        'jog_joint': 'link_01__link_02',
        'demo_target': [0.2, 0.2, 0.85],
        'demo_rpy': [3.14159, -1.5708, 0.7854],  # tool horizontal
    },
    'aubo_i10': {
        'srdf': 'config/aubo_i10.srdf',
        'controllers': 'config/aubo_i10_moveit_controllers.yaml',
        'arm_group': 'aubo_i10_arm',
        'jog_joint': 'upperArm_joint',
        # (0.2, 0.2) is too close to the base for the i10's offsets; and with the tool held horizontal
        # the constrained move down does not plan, so the tool points down
        'demo_target': [0.6, 0.2, 0.85],
        'demo_rpy': [3.14159, 0.0, 0.0],
    },
}


def moveit_config(robot):
    """MoveItConfigs for robot; its URDF is examplerobot_description/urdf/<robot>.xacro."""
    spec = ROBOTS[robot]
    xacro_file = os.path.join(get_package_share_directory('examplerobot_description'), 'urdf', robot + '.xacro')
    return (
        MoveItConfigsBuilder(robot, package_name='examplerobot_moveit_config')
        .robot_description(file_path=xacro_file)
        .robot_description_semantic(file_path=spec['srdf'])
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .trajectory_execution(file_path=spec['controllers'])
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )
