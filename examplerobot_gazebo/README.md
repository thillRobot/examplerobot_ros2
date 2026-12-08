# examplerobot_gazebo
Launch file, world and controller config to run examplerobot in Gazebo Harmonic with `ros2_control`.

```
ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py            # with GUI
ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py gz_args:=-s  # headless
```

- `launch/examplerobot_gazebo.launch.py`: starts Gazebo, `robot_state_publisher`, spawns the robot, bridges `/clock` and the wrist camera, and spawns the controllers
- `config/ros2_controllers.yaml`: `joint_state_broadcaster`, `arm_controller` and `gripper_controller` (position-commanded `joint_trajectory_controller`s)
- `worlds/exampleworld.sdf` (default): the table and PC scene; the robot spawns on the table (`x`, `y`, `z`, `yaw` launch args) and is fixed there
- `worlds/empty.sdf`: just a ground plane and sun
- `scripts/spawn_modelnet.py`: drops [ModelNet40](https://modelnet.cs.princeton.edu/) objects onto the table
- `tools/make_exampleworld_assets.py`: builds `worlds/exampleworld/` (meshes and textures) from `worlds/exampleworld.dae`

## The scene

`exampleworld.dae` is the original untextured scene. `tools/make_exampleworld_assets.py` splits it into floor, table top, table frame and PC, enlarges the table to 2 x 2 m (`TABLE_SIZE`), adds texture coordinates, and draws tileable textures (wood, floor tiles, brushed metal, plastic). Run it again after changing the table size:

```
cd examplerobot_gazebo && python3 tools/make_exampleworld_assets.py
```

The table top is at z = 1.767 m. If the table or PC moves, update `examplerobot_moveit_config/config/exampleworld.scene` to match.

## ModelNet40 objects

```
ros2 run examplerobot_gazebo spawn_modelnet.py cup                          # first cup of ModelNet40/cup/test
ros2 run examplerobot_gazebo spawn_modelnet.py bottle --index 3 --size 0.2 --x 0.45 --y -0.55
ros2 run examplerobot_gazebo spawn_modelnet.py /path/to/model.off
```

The dataset is looked for in `$MODELNET40_DIR`, then `$ROS_WS/ModelNet40`. ModelNet meshes have no units, so each object is scaled so its largest side is `--size` metres (default 0.15). The visual uses the full mesh; collisions use its convex hull (so a cup has no hole that physics knows about). The default position is 0.45 m in front of the robot.

## Wrist camera

The camera on the gripper publishes `/camera/image` and `/camera/camera_info` (640 x 480, 15 Hz, frame `camera_optical_frame`). The world files load the `Sensors` system, which renders it.

```
ros2 run rqt_image_view rqt_image_view /camera/image
```
