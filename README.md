# examplerobot_ros2
This is a collection of ROS packages for `examplerobot`, a 6DOF manipulator from URDF.

<img src="examplerobot_gazebo/png_images/examplerobot_scene.png" alt="examplerobot in Gazebo, with ModelNet40 objects on the table" width="400"/>

The robot is a 6DOF articulated robot arm with a spherical wrist. On its last link there is a two-finger parallel gripper and a wrist camera (`examplerobot_description/urdf/gripper_camera.xacro`), and a second camera on top of its first cylinder, which turns with the first joint, looks out over the table (`base_camera.xacro`).

The launch files can also run an [AUBO i10](https://github.com/AuboRobot/aubo_robot) (6DOF, about 1.35 m reach) with the same gripper and camera: add `robot:=aubo_i10` (see [Robots](#robots)).

## Denavit-Hartenberg (DH) Convention
The frame assigments for each link follow the modified Denavit and Hartenberg convention, and the parameters can be seen in `examplerobot_description/config/dh_parameters.txt`. Classical (Spong) DH is preferred, but is not currently used because of URDF integration issue (please correct me if I am wrong).    

## Packages
- `examplerobot_description`: physical description of the robots (geometry, mass, etc.) in URDF with xacro, plus their `ros2_control` joints
- `examplerobot_gazebo`: Gazebo (Harmonic) world, launch file and controller config
- `examplerobot_moveit_config`: MoveIt 2 configuration (SRDF, kinematics, controllers, planning scene) and a launch file for Gazebo + MoveIt + RViz
- `examplerobot_interface`: MoveIt 2 C++ examples (MoveGroupInterface and Servo), a visual servoing demo with the wrist and base cameras (Python, and the same node in C++), and few-shot part recognition with the wrist camera (Python)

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

This starts Gazebo with the scene (a 48 x 48 in welding table on a platform, with a PC on its shelf), puts the robot at the middle of the table's back edge (the far edge in the default view, fixed to the table, facing its centre), and starts three controllers: `joint_state_broadcaster` (publishes `/joint_states`), `arm_controller` and `gripper_controller` (`joint_trajectory_controller`s). Options: `robot:=` (`examplerobot` or `aubo_i10`), `tool:=torch` (a welding torch in place of the gripper, AUBO i10 only, see [Welding torch](#welding-torch)), `x:=`, `y:=`, `z:=`, `yaw:=` spawn pose, `world:=` world file, `gz_args:=-s` to run without the GUI.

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

The wrist camera publishes `/camera/image` and `/camera/camera_info`, the base camera `/base_camera/image` and `/base_camera/camera_info`. Both views are also shown in panels in the Gazebo window. Objects from [ModelNet40](https://modelnet.cs.princeton.edu/) can be dropped onto the table:

```
ros2 run examplerobot_gazebo spawn_modelnet.py cup --x 1.10 --y 0.0
```

or welded steel and aluminum parts from a library of 100, made with the [VoteNet/FeatureNet](https://github.com/thillRobot/votenet/tree/devel) part generator:

```
ros2 run examplerobot_gazebo spawn_weld_parts.py --random 5
```

<img src="examplerobot_gazebo/png_images/weld_parts.png" alt="weld parts on the fixture table" width="700"/>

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

### Visual servoing demo

The gripper finds a red bowl with its cameras and moves to hover above it, and it keeps following the bowl when the bowl moves. The final approach is *eye-in-hand* visual servoing: the wrist camera rides on the gripper, and the loop from camera image to arm motion is closed on every camera frame. The base camera, on top of the robot's first cylinder, finds the bowl when the wrist camera cannot see it. The demo knows only:

- the cameras' images (`/camera/image`, `/base_camera/image`) and their calibration (`/camera/camera_info`, `/base_camera/camera_info`)
- the joint angles (`/joint_states`)
- the robot's kinematics, read from its URDF (`/robot_description`)

It does not ask Gazebo, TF or MoveIt where anything is, and it never learns where the bowl is except through the cameras. It works with both robots. It needs only the Gazebo simulation (no MoveIt):

```
ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py robot:=aubo_i10
ros2 run examplerobot_gazebo spawn_modelnet.py bowl --color 0.8 0.05 0.05 --x 0.85 --y 0.15   # a red bowl
ros2 launch examplerobot_interface visual_servo.launch.py robot:=aubo_i10
```

The demo is written twice, as the same ROS node with the same topics, parameters and log: in Python (`scripts/visual_servo.py`, the default) and in C++ (`src/visual_servo.cpp`, with Eigen). Run the C++ one with `language:=cpp`.

To see what each camera sees and what the demo detects (the bowl tinted green, a white cross on its centre):

```
ros2 run rqt_image_view rqt_image_view /visual_servo/debug_image        # wrist camera
ros2 run rqt_image_view rqt_image_view /visual_servo/base_debug_image   # base camera
```

The demo also sends these two images to Gazebo, so the camera panels in the Gazebo window can show them instead of the plain camera views: press a panel's refresh button and pick `/visual_servo/debug_image` or `/visual_servo/base_debug_image`.

To see it track, move the bowl: in Gazebo select the bowl, press `T` (translate) and drag it across the table. The arm follows it while the wrist camera sees it. If it loses the bowl (or the bowl starts out of view, as with `--x 0.80 --y -0.50`), the base camera finds it again.

<img src="examplerobot_gazebo/png_images/examplerobot_visual_servo.png" alt="visual servoing: Gazebo, the base camera and the wrist camera, at the start pose and above the bowl" width="800"/>

Left to right: Gazebo, the base camera, the wrist camera (the dark shape at the top is a finger). Top: the start pose. The bowl is out of the wrist camera's view, which sees only the orange vase (ignored), but the base camera sees it. Bottom: the gripper above the bowl, which is now in the middle of the wrist camera's view.

<img src="examplerobot_gazebo/png_images/aubo_base_camera.png" alt="the base camera on top of the AUBO i10's shoulder" width="300"/>

The base camera on the AUBO i10: at the front edge of the shoulder's top, facing where the arm reaches, tilted 0.5 rad (29°) down. It turns with the first joint. On examplerobot the upper arm swings over the top of the first cylinder, so the camera sits on a bracket beside it.

#### How it works

The code is `examplerobot_interface/scripts/visual_servo.py` (the loop) and `kinematics.py` (forward kinematics and the Jacobian), or in C++ `src/visual_servo.cpp` and `src/kinematics.hpp`, function for function the same, with each formula written out in its comments. After moving the arm to a start pose, it runs these steps on every camera frame (both cameras run at 15 Hz):

```
 camera image ──► 1. find the bowl ──► pixel (u, v)
                                          │
 camera_info  ──────────────────────────► 2. locate it ──► bowl position (x, y) on the table, in the robot base frame
 joint angles ──► forward kinematics ───►    │
                  (camera pose)               ▼
                                          3. choose the goal (by which camera sees the bowl)
                                             │
 joint angles ──► forward kinematics, ──► 4. move ──► joint velocities ──► 5. arm trajectory controller
                  Jacobian (tool pose)
```

Steps 1 and 2 are the same for both cameras; only the camera's kinematic chain and `camera_info` differ. Base camera frames stop after step 2: they only update where the base camera sees the bowl. Wrist camera frames go on to steps 3 to 5.

All positions are in the robot's base frame (`base_link`). The robot stands on the table, so the table top is the plane z = 0 in that frame.

**0. Kinematics from the URDF.** `kinematics.py` follows the URDF's joints from `base_link` to a link: to `end_effector` (the point between the fingertips) for the tool, to `camera_optical_frame` for the wrist camera, and to `base_camera_optical_frame` for the base camera (whose chain has one moving joint, the first). Each joint has a fixed transform from its parent link (its `origin`) followed by its motion: a rotation by angle $q_i$ about its axis (Rodrigues' formula) for a revolute joint. The pose of the last link is the product, in order:

$$T(q) = \prod_i \text{Origin}_i \cdot \text{Motion}_i(q_i)$$

The geometric Jacobian $J(q)$ (6 x 6) gives the tool's linear and angular velocity for given joint velocities, $[v;\ \omega] = J\,\dot q$. Its column for revolute joint $i$, with axis $z_i$ through point $p_i$ (both in the base frame), is $[z_i \times (p_{tool} - p_i);\ z_i]$: turning about that axis moves the tool along a circle around it. (`kinematics.py` is checked against finite differences of $T(q)$ and against `robot_state_publisher`'s TF.)

**1. Find the bowl in the image.** A pixel counts as red when its red channel is above 60 (of 255), green and blue are both under half of red, and green and blue are about equal. Using ratios, not fixed colours, makes the test work in light and in shade: the brightly lit parts of the bowl have green and blue at 0.3-0.4 of red, the shaded parts around 0.25. The "about equal" condition rejects orange (green well above blue), and the "under half of red" one rejects purple (blue above red). The bowl's pixel position $(u, v)$ is the mean column and row of the red pixels. With fewer than 100 red pixels the camera does not see the bowl.

**2. From the pixel to a point on the table.** A pinhole camera maps a point $(x, y, z)$ in the camera's optical frame (z forward, x right, y down) to the pixel

$$u = f_x \frac{x}{z} + c_x, \qquad v = f_y \frac{y}{z} + c_y$$

where $f_x, f_y, c_x, c_y$ are in the camera matrix `K` of `camera_info`. Going backwards, the pixel $(u, v)$ is seen along the ray with direction $d = \big((u - c_x)/f_x,\ (v - c_y)/f_y,\ 1\big)$, but one pixel does not tell how far along the ray the bowl is. Here the table answers that: the bowl stands on it. Forward kinematics of the current joint angles gives the camera's pose $T_{cam}$ (position $o$, rotation $R$), so in the base frame the ray is $o + s\,R\,d$ for $s > 0$. It meets the plane $z = h$ at

$$s = \frac{h - o_z}{(R\,d)_z}, \qquad p_{bowl} = o + s\,R\,d$$

$h$ (`bowl_height`, 0.03 m) is the height of the bowl's visible centre above the table. For the wrist camera it matters little: from above, the ray is nearly vertical. The base camera looks across the table, so its ray is shallow, and a small error in $h$ (or in the centre of the part of the bowl it sees) moves the point several centimetres. Its estimate is good to a few centimetres (up to 7 cm in the tests), enough to bring the wrist camera above the bowl.

**3. Choose the goal.** Each wrist camera frame, by which camera sees the bowl:

| who sees the bowl | goal |
|---|---|
| the wrist camera | the tool above the bowl, `hover_height` (0.2 m) above the table |
| not the wrist camera, but a camera saw it before | the tool above where it was last seen, by either camera, at `look_height`, so the wrist camera looks down at it from high up and sees it |
| neither | turn the first joint back and forth between -`search_range` and +`search_range` (±1.4 rad; at 0 the arm faces down the table), at `search_speed`, moving no other joint; the base camera turns with it and looks over the table |

The wrist camera's measurement always wins: it is the accurate one. Where the bowl was last seen is updated by both cameras, so it is the newest sighting, and kept until the tool gets there (within 2 cm); if the wrist camera still sees nothing then, the bowl is not there any more, and the search starts. The search covers the table in front of the robot: with the camera's ±37° field of view, ±1.4 rad sees ±117° about the table's direction.

**4. Move toward the goal.** The goal is the tool at $g$, pointing straight down. With the tool at $p$ and its z axis (the direction it points) $z_t$, the tool should move with

$$v = k\,(g - p)\ \text{(at most 0.15 m/s)}, \qquad \omega = k_r\,(z_t \times z_{down})$$

$v$ shrinks as the tool gets close, so it slows down and stops on the goal. $z_t \times z_{down}$ is the axis to turn about to point the tool down, and its length is the sine of the angle still to turn. The turn about the tool's own axis does not matter: a gripper pointing down can face any way about the vertical. So only 5 velocities are asked for. In the tool frame (rotation $R_t$) the angular velocity's z component is that turn, so the rows of the task are the 3 linear ones and the tool-frame x and y angular ones:

$$A = \begin{bmatrix} J_v \\ (R_t^\top J_\omega)_{xy} \end{bmatrix}, \qquad b = \begin{bmatrix} v \\ (R_t^\top \omega)_{xy} \end{bmatrix}$$

The joint velocities solve $A\,\dot q = b$ by damped least squares:

$$\dot q = A^\top (A A^\top + \lambda^2 I)^{-1}\, b$$

With $\lambda = 0$ this is the smallest $\dot q$ that gives the 5 velocities exactly. The damping $\lambda$ (0.05) keeps $\dot q$ small near a singular pose, where some tool velocity would need very fast joints, at the cost of following $b$ a little less exactly there. If any joint would go faster than 0.6 rad/s, all are slowed by the same factor, so the tool keeps its direction.

**5. Send it to the arm.** The arm's `joint_trajectory_controller` takes a trajectory of joint positions on `/arm_controller/joint_trajectory`, so the joint velocities are integrated into a position command: each frame the command moves by $\dot q\,\Delta t$ (the time since the last frame), and the demo sends it as a one-point trajectory to be reached in 0.15 s. The next frame comes after 0.067 s and replaces it, so the arm moves at $\dot q$ and never reaches a point to stop at while the bowl is away. Because the bowl is measured again in every frame, errors in one step (a slightly wrong ray, the arm lagging behind its command) are corrected in the next: that is what closes the loop.

Two details matter here:

- The command is integrated from the last command, not from the measured joint angles. The simulated joints follow their command about 0.1 s late, and the controller starts each new trajectory from the measured angles. So a command of "measured angles $+ \dot q \cdot 0.15$ s" moves the arm at only about a quarter of $\dot q$ (measured: 0.076 rad/s for 0.3 rad/s asked). Integrated, it moves at $\dot q$. The command may run at most `max_lead` (0.3 rad) ahead of the measured angles, so it cannot run away if the arm is held back.
- Only positions are sent: the controller rejects a trajectory whose last point has a velocity.

**The start pose.** Before servoing, the tool goes to a point in front of the robot (`look_distance`, `look_height`), pointing down, so the wrist camera sees the table. The joint angles for it are found by running the same controller (step 4) on the kinematic model alone, from the current joint angles, until the tool is there; then the arm moves there in one trajectory.

**Position-based visual servoing.** The demo turns the image measurement into a position (step 2) and controls the tool's position (step 4). That is position-based visual servoing (PBVS). The other classic way, image-based visual servoing (IBVS), controls the pixel position directly: it moves the camera so that $(u, v)$ goes to a chosen pixel, using the image Jacobian (how a pixel moves when the camera moves). Both close the loop through the camera. Using a second camera to find the target and the wrist camera to reach it accurately is a common pairing: a camera that sees the whole workspace is rarely precise, and a precise camera close to the target rarely sees the whole workspace.

**Parameters** (`visual_servo.launch.py` sets the start pose for each robot):

| parameter | default | meaning |
|---|---|---|
| `look_distance`, `look_height` | 0.55, 0.45 m (AUBO i10); 0.40, 0.25 m (examplerobot) | start pose of the tool: in front of the base, above the table; `look_height` is also the height for looking down at where the base camera saw the bowl |
| `hover_height` | 0.20 m | goal height of the tool (the point between the fingertips) above the table |
| `bowl_height` | 0.03 m | height of the plane where the pixel's ray is intersected |
| `gain`, `max_speed` | 1.5 /s, 0.15 m/s | tool speed per metre of error, and its limit |
| `turn_gain` | 2.0 /s | turning speed per radian of tilt from straight down |
| `max_joint_speed` | 0.6 rad/s | joint speed limit |
| `damping` | 0.05 | $\lambda$ of the damped least squares |
| `lookahead` | 0.15 s | each command is to be reached this much later |
| `max_lead` | 0.3 rad | how far the command may run ahead of the measured joint angles |
| `search_range`, `search_speed` | 1.4 rad, 0.3 rad/s | how far either way, and how fast, the first joint turns when neither camera sees the bowl |

**Limitations.**

- The bowl is found by colour alone: it must be the only red object in view.
- It stops about 1 cm from the bowl's true centre: the fingers hide part of the bowl from the wrist camera, so the mean of the visible red pixels is a little off the middle.
- The joint angles are the latest ones, not the ones at the moment the image was taken. At these speeds the difference is small, and the next frame corrects it.
- Nothing checks for collisions: the arm moves straight toward the goal. The start pose and the hover height keep it above the table and the objects on it.
- The bowl must be within reach. examplerobot can hold its tool pointing down 0.2 m above the table only up to about 0.55 m from its base axis (the AUBO i10 much farther); beyond that the arm stretches toward the bowl and stops short.
- The search sees the table in front of the robot, not behind it, and the arm itself can hide the bowl from the base camera.

### Few-shot part recognition

The robot learns a part by photographing it with the wrist camera, in about 30 s, and can then tell which learned part an unknown part is, or that it is none of them:

```
ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py robot:=aubo_i10
ros2 run examplerobot_gazebo spawn_weld_parts.py weld_part_007 --x 0.70 --y 0     # a part on the imaging spot
ros2 run examplerobot_interface part_scanner.py learn bracket_a                    # learn it as bracket_a
# ... learn more parts the same way, then put any part on the spot:
ros2 run examplerobot_interface part_scanner.py classify
ros2 run examplerobot_interface part_scanner.py list                               # or forget NAME
```

It needs [PyTorch](https://pytorch.org/) and torchvision, which ROS does not install. One way is a virtual environment that can still see the ROS Python packages, and running the scripts with its Python:

```
python3 -m venv --system-site-packages ~/fsvenv && ~/fsvenv/bin/pip install torch torchvision
~/fsvenv/bin/python install/examplerobot_interface/lib/examplerobot_interface/part_scanner.py classify
```

**How it works** (`examplerobot_interface/scripts/few_shot.py`, `part_scanner.py`). This is metric-based few-shot learning, as in Prototypical Networks and SimpleShot: nothing is trained, so one look at a part is enough to learn it.

1. **Photograph.** The imaging spot is 0.6 m in front of the robot, at (0.70, 0) in the world (`--spot` moves it). The arm puts the wrist camera 0.7 m from the spot: once straight down, then at points on a ring around the spot, looking down at 50 degrees (8 around the ring to learn, 4 to classify). For each viewpoint, inverse kinematics (damped least squares on the URDF chain to `camera_optical_frame`) gives the joint angles. The solver is restarted from other angles if it gets stuck, or if the arm would be in the picture: the check takes the arm as thick line segments through its joints and tests whether any of it is inside the cone the classifier's crop sees. Viewpoints the arm cannot reach, or only with itself in the way, are skipped (with the AUBO i10 and the torch: two of 9 for learning, two of 5 for classifying). The arm goes there, and the next image is kept once it is still. The middle 340 x 340 pixels of each image (about 0.5 m of table) are used. With the welding torch, the nozzle is in the top of every picture; it is painted over in grey first (`tool_mask` in `part_scanner.py` projects the torch's meshes through the camera model to find its pixels), so it does not make all parts look alike.
2. **Embed.** A ResNet-50 trained on ImageNet, without its last layer, turns each picture into 2048 numbers: a feature vector. Pictures of the same object from similar viewpoints give similar vectors.
3. **Learn.** The part's feature vectors are stored under its name in `~/.ros/part_library/NAME/`, with the pictures. The straight-down picture is also stored turned in 30 degree steps, which is what the camera would see if the part were turned, so a part is recognised however it lies.
4. **Classify.** Each picture of the unknown part is compared with every stored picture by cosine similarity. A part's score is the similarity of each picture's closest stored picture of that part, averaged over the pictures. The best part wins if it scores at least `--threshold` (0.85); otherwise the part is unknown.

`few_shot_eval.py` tests it in simulation. It learns some weld parts, then puts each back on the spot turned to a random angle and up to 3 cm off centre and classifies it, and then tries parts that were not learned:

```
~/fsvenv/bin/python install/examplerobot_interface/lib/examplerobot_interface/few_shot_eval.py --learn 10 --unknown 5
```

Two runs, of 10 learned and 5 unknown parts each, with the AUBO i10 and the welding torch:

| | learned parts recognised | unknown parts reported as unknown | score of the right part | best score of an unknown part |
|---|---|---|---|---|
| `--seed 1` | 10 of 10 | 5 of 5 | 0.860 to 0.930 | 0.752 to 0.840 |
| `--seed 2` | 8 of 10 | 4 of 5 | 0.815 to 0.932 | 0.800 to 0.864 |

The threshold, 0.85, was chosen from these two runs: it gets the most of the 30 tests right (27).

Telling learned parts apart works well: the right part ranked first in 19 of the 20 tests, at random angles. The exception was weld_part_037, ranked just behind weld_part_022, a part of the same build (a base plate with two upright plates). Saying "unknown" is harder, because the scores are close: every weld part is grey metal plates on the same table. The unknown part that got through was a two-plate aluminum part, which scored 0.864 against a learned two-plate steel part of about the same size; the learned part that fell short, weld_part_078, is mostly a thin upright plate, which the nozzle hides in the straight-down picture. A higher threshold rejects more unknown parts but also more learned ones. Also tried, with no clear gain on these parts: greying out the table (by subtracting a picture of the empty spot), subtracting the mean feature vector (SimpleShot's centring), and DINOv2 in place of ResNet-50.

`few_shot_demo.py` records a video of it (about 4 minutes; one is in [examplerobot_gazebo/videos/few_shot_demo.mp4](examplerobot_gazebo/videos/few_shot_demo.mp4)): the robot learns three parts, then classifies them turned to new angles and a part it has not learned. The video shows a scene camera added for the demo and the wrist camera side by side, with the pictures taken, the learned parts and the score bars, and subtitles that explain each step:

```
~/fsvenv/bin/python install/examplerobot_interface/lib/examplerobot_interface/few_shot_demo.py --output few_shot_demo.mp4
```

Limits:

- The part must be on the imaging spot, within a few centimetres of its middle, and alone; the pictures are fixed crops, not detections.
- A part's size is part of what is learned (the crop is a fixed size), so a part is recognised at the size it was learned, as here.
- The arm moves between viewpoints in joint space without checking for collisions. The viewpoints are 0.7 m from the spot, well above parts up to 18 in.
- The threshold suits these weld parts; for other parts, measure it again with `few_shot_eval.py`.

### Robots

Every launch file takes `robot:=examplerobot` (default) or `robot:=aubo_i10`; use the same value for the simulation and the examples:

```
ros2 launch examplerobot_moveit_config moveit_gazebo.launch.py robot:=aubo_i10
ros2 launch examplerobot_interface examplerobot_interface_ompl.launch.py robot:=aubo_i10
```

#### Welding torch

The AUBO i10 can carry a robot welding torch in place of the gripper, modelled on `examplerobot_gazebo/png_images/welding_torch.png`:

```
ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py robot:=aubo_i10 tool:=torch
ros2 launch examplerobot_interface visual_servo.launch.py robot:=aubo_i10 language:=cpp   # works with the torch too
```

<img src="examplerobot_gazebo/png_images/aubo_welding_torch.png" alt="the AUBO i10 with the welding torch: aluminium bracket, chrome clamp holding the black torch body, bent chrome neck, copper nozzle" width="500"/>

An aluminium bracket, a strip leaning back from the flange, holds a chrome clamp, and the black torch body slides in the clamp so that its back end is flush with the clamp. The neck bends the torch 90 degrees from the flange axis down to a copper nozzle, with the contact tip and 15 mm of wire past it. The end of the wire is the `end_effector` frame (the tool centre point), its z axis along the nozzle. The wrist camera sits flat on the bracket strip's edge near the flange, looking along the nozzle, tilted 36.7 degrees towards it, so it sees the nozzle's tip at the top of its picture. There are no fingers, so `gripper_controller` is not started. The torch is `examplerobot_description/urdf/welding_torch.xacro`; its meshes come from `examplerobot_description/tools/make_welding_torch.py`, which also prints the numbers the xacro needs if the torch's dimensions change. MoveIt still uses the gripper (`tool:=torch` is a Gazebo launch option only).

With the torch, the visual servoing test passes except when the bowl is very close to the robot (about 0.35 m from its base axis). There the tool centre point is 16 cm from the flange, and holding it 0.2 m above the bowl folds the elbow to 2.8 rad. The demo's solver leaves the rotation about the nozzle free, so it does not swing the torch round to put the flange on the outside, and it stops 12 cm short.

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
