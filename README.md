# examplerobot_ros2
This is a collection of ROS packages for `examplerobot`, a 6DOF manipulator from URDF.

<img src="examplerobot_gazebo/png_images/examplerobot_scene.png" alt="examplerobot in Gazebo, with ModelNet40 objects on the table" width="400"/>

The robot is a 6DOF articulated robot arm with a spherical wrist. On its last link there is a two-finger parallel gripper and a wrist camera (`examplerobot_description/urdf/gripper_camera.xacro`).

The launch files can also run an [AUBO i10](https://github.com/AuboRobot/aubo_robot) (6DOF, about 1.35 m reach) with the same gripper and camera: add `robot:=aubo_i10` (see [Robots](#robots)).

## Denavit-Hartenberg (DH) Convention
The frame assigments for each link follow the modified Denavit and Hartenberg convention, and the parameters can be seen in `examplerobot_description/config/dh_parameters.txt`. Classical (Spong) DH is preferred, but is not currently used because of URDF integration issue (please correct me if I am wrong).    

## Packages
- `examplerobot_description`: physical description of the robots (geometry, mass, etc.) in URDF with xacro, plus their `ros2_control` joints
- `examplerobot_gazebo`: Gazebo (Harmonic) world, launch file and controller config
- `examplerobot_moveit_config`: MoveIt 2 configuration (SRDF, kinematics, controllers, planning scene) and a launch file for Gazebo + MoveIt + RViz
- `examplerobot_interface`: MoveIt 2 C++ examples (MoveGroupInterface and Servo)

## Environment

This repository targets Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic. The ROS 1 version is in [examplerobot_ros](https://github.com/thillRobot/examplerobot_ros) (`noetic` branch).

```
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-moveit ros-jazzy-moveit-servo
```

Put this repository in the `src` folder of a colcon workspace and build it.

```
mkdir -p ~/examplerobot_ws/src && cd ~/examplerobot_ws/src
git clone https://github.com/thillRobot/examplerobot_ros2.git
cd ~/examplerobot_ws
colcon build --symlink-install
source install/setup.bash
```

## Usage

### Gazebo simulation

```
ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py
```

This starts Gazebo with the scene (a 2 x 2 m welding table on a platform, with a PC on its shelf), puts the robot at the middle of the table's back edge (the far edge in the default view, fixed to the table, facing its centre), and starts three controllers: `joint_state_broadcaster` (publishes `/joint_states`), `arm_controller` and `gripper_controller` (`joint_trajectory_controller`s). Options: `robot:=` (`examplerobot` or `aubo_i10`), `x:=`, `y:=`, `z:=`, `yaw:=` spawn pose, `world:=` world file, `gz_args:=-s` to run without the GUI.

Move the arm by sending a trajectory:

```
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{
  trajectory: {
    joint_names: [base_link__link_01, link_01__link_02, link_02__link_03, link_03__link_04, link_04__link_05, link_05__link_06],
    points: [{positions: [0.5, -0.3, 0.4, 0.2, 0.3, -0.5], time_from_start: {sec: 3}}]
  }}"
```

Open the gripper (each finger moves 0 to 0.06 m from the middle; 0 is closed):

```
ros2 action send_goal /gripper_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{
  trajectory: {
    joint_names: [gripper_left_finger_joint, gripper_right_finger_joint],
    points: [{positions: [0.06, 0.06], time_from_start: {sec: 1}}]
  }}"
```

The wrist camera publishes `/camera/image` and `/camera/camera_info`. Objects from [ModelNet40](https://modelnet.cs.princeton.edu/) can be dropped onto the table:

```
ros2 run examplerobot_gazebo spawn_modelnet.py cup --x 1.10 --y 0.0
```

<img src="examplerobot_gazebo/png_images/examplerobot_wrist_camera.png" alt="the gripper above a cup, and the wrist camera image" width="700"/>

See `examplerobot_gazebo/README.md` for more about the scene, the objects and the camera.

### MoveIt

Start the simulation with MoveIt and RViz (plan and execute with the MotionPlanning panel):

```
ros2 launch examplerobot_moveit_config moveit_gazebo.launch.py
```

The table and floor are added to MoveIt's planning scene (`examplerobot_moveit_config/config/exampleworld.scene`), so plans avoid them. That file matches the default spawn pose. The planning groups are `examplerobot_arm` (the 6 joints; it moves the `end_effector` frame between the fingertips) and `gripper`, with the named states `open` and `closed`.

With that running, in a second terminal run one of the C++ examples:

```
ros2 launch examplerobot_interface examplerobot_interface_ompl.launch.py    # open gripper, pose goal, move with an orientation constraint, close gripper
ros2 launch examplerobot_interface examplerobot_interface_servo.launch.py   # real-time jogging with moveit_servo
```

<img src="examplerobot_gazebo/png_images/examplerobot_moveit_demo.png" alt="the OMPL demo: start, pose goal, constrained move down" width="800"/>

The OMPL demo in Gazebo: start, after the pose goal, after the constrained move down.

[![path constraints demo 01](https://img.youtube.com/vi/2-xvE710MgQ/0.jpg)](https://www.youtube.com/watch?v=2-xvE710MgQ)

The path constraints demo running in ROS 1 (click to watch on Youtube).

### Robots

Every launch file takes `robot:=examplerobot` (default) or `robot:=aubo_i10`; use the same value for the simulation and the examples:

```
ros2 launch examplerobot_moveit_config moveit_gazebo.launch.py robot:=aubo_i10
ros2 launch examplerobot_interface examplerobot_interface_ompl.launch.py robot:=aubo_i10
```

The AUBO i10 (`examplerobot_description/urdf/aubo_i10.xacro`) is ported from the ROS 1 `aubo_description` package of [AuboRobot/aubo_robot](https://github.com/AuboRobot/aubo_robot) (`Noetic` branch); its meshes are in `examplerobot_description/meshes/aubo_i10` (BSD license, see the README there). It has the same gripper, wrist camera, `end_effector` frame and controller names as examplerobot. Its joints are `shoulder_joint`, `upperArm_joint`, `foreArm_joint`, `wrist1_joint`, `wrist2_joint` and `wrist3_joint`, its controllers are in `examplerobot_gazebo/config/ros2_controllers_aubo_i10.yaml`, and its MoveIt planning group is `aubo_i10_arm` (`examplerobot_moveit_config/config/aubo_i10.srdf`). The robots and their files are listed in `examplerobot_moveit_config/launch/robots.py` (and in `ROBOTS` of the Gazebo launch file).

### Docker

`docker/` has a ROS 2 Jazzy image (the ROS 1 image is `Dockerfile.noetic`). See the comments at the top of `docker/docker-compose.yaml`.

```
cd docker
export ROS_WS_PATH=~/examplerobot_ws   # folder that contains src/examplerobot_ros2
xhost +local:
docker compose build
docker compose run --rm gazebo         # build the workspace and launch the simulation
docker compose run --rm moveit         # or: simulation + MoveIt + RViz
docker compose run --rm dev            # or just a shell
```
