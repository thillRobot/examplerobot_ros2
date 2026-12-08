# examplerobot_gazebo
Launch file, world and controller config to run examplerobot in Gazebo Harmonic with `ros2_control`.

```
ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py            # with GUI
ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py robot:=aubo_i10   # the AUBO i10
ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py gz_args:=-s  # headless
```

- `launch/examplerobot_gazebo.launch.py`: starts Gazebo, `robot_state_publisher`, spawns the robot (`robot:=examplerobot` or `aubo_i10`), bridges `/clock` and the wrist camera, and spawns the controllers
- `config/ros2_controllers.yaml`: `joint_state_broadcaster`, `arm_controller` and `gripper_controller` (position-commanded `joint_trajectory_controller`s); `config/ros2_controllers_aubo_i10.yaml`: the same for the AUBO i10
- `worlds/exampleworld.sdf` (default): the welding table and PC scene; the robot spawns at the middle of the table's back edge, facing its centre (`x`, `y`, `z`, `yaw` launch args, default 1.55, 0, 1.767, pi) and is fixed there
- `worlds/empty.sdf`: just a ground plane and sun
- `scripts/spawn_modelnet.py`: drops [ModelNet40](https://modelnet.cs.princeton.edu/) objects onto the table
- `tools/make_exampleworld_assets.py`: builds `worlds/exampleworld/` (meshes and textures) from `worlds/exampleworld.dae`
- `tools/make_welding_table.py`: builds the welding table (`worlds/exampleworld/welding_top.obj`, `steel.png` and the `welding_table` model in `worlds/exampleworld.sdf`)

## The scene

`exampleworld.dae` is the original untextured scene. `tools/make_exampleworld_assets.py` splits it into floor, table top, table frame and PC, enlarges the table to 2 x 2 m (`TABLE_SIZE`), adds texture coordinates, and draws tileable textures (wood, floor tiles, brushed metal, plastic). The world uses its floor and PC; the wooden table top and frame it makes are no longer used.

The table is a 2 x 2 m welding table made by `tools/make_welding_table.py`: a 41 mm steel top with 0.5" holes on a 2" grid, legs of 5" angle iron (L5 x 5 x 3/8), 3" angle iron under the top, and a 1/4" steel shelf 0.2 m above the platform. The script writes the top mesh and steel texture, and the `welding_table` model between the `BEGIN`/`END welding_table` comments in `exampleworld.sdf`. The holes are only in the visual; the top collides as a solid box. Run it again after changing its dimensions:

```
cd examplerobot_gazebo && python3 tools/make_welding_table.py
```

The PC is on the shelf (the `pose` of its visual and collision in `exampleworld.sdf`). The table top is at z = 1.767 m. If the table or robot moves, update `examplerobot_moveit_config/config/exampleworld.scene` (and `TABLE_TOP_Z` in `scripts/spawn_modelnet.py`) to match.

## ModelNet40 objects

```
ros2 run examplerobot_gazebo spawn_modelnet.py cup                          # first cup of ModelNet40/cup/test
ros2 run examplerobot_gazebo spawn_modelnet.py bottle --index 3 --size 0.2 --x 0.45 --y -0.55
ros2 run examplerobot_gazebo spawn_modelnet.py guitar --index 1 --size 1.4 --flip  # turned upside down
ros2 run examplerobot_gazebo spawn_modelnet.py /path/to/model.off
```

The dataset is looked for in `$MODELNET40_DIR`, then `$ROS_WS/ModelNet40`. ModelNet meshes have no units, so each object is scaled so its largest side is `--size` metres (default 0.15). The visual uses the full mesh; collisions use its convex hull (so a cup has no hole that physics knows about). The default position is 0.45 m in front of the robot, at (1.10, 0).

## Wrist camera

The camera on the gripper publishes `/camera/image` and `/camera/camera_info` (640 x 480, 15 Hz, frame `camera_optical_frame`). The world files load the `Sensors` system, which renders it.

```
ros2 run rqt_image_view rqt_image_view /camera/image
```
