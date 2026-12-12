# examplerobot_gazebo
Launch file, world and controller config to run examplerobot in Gazebo Harmonic with `ros2_control`.

```
ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py            # with GUI
ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py robot:=aubo_i10   # the AUBO i10
ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py gz_args:=-s  # headless
```

- `launch/examplerobot_gazebo.launch.py`: starts Gazebo, `robot_state_publisher`, spawns the robot (`robot:=examplerobot` or `aubo_i10`), bridges `/clock` and the two cameras, and spawns the controllers
- `config/ros2_controllers.yaml`: `joint_state_broadcaster`, `arm_controller` and `gripper_controller` (position-commanded `joint_trajectory_controller`s); `config/ros2_controllers_aubo_i10.yaml`: the same for the AUBO i10
- `worlds/exampleworld.sdf` (default): the welding table and PC scene; the robot spawns at the middle of the table's back edge, facing its centre (`x`, `y`, `z`, `yaw` launch args, default 1.30, 0, 1.767, pi) and is fixed there
- `worlds/empty.sdf`: just a ground plane and sun
- `scripts/spawn_modelnet.py`: drops [ModelNet40](https://modelnet.cs.princeton.edu/) objects onto the table
- `scripts/spawn_weld_parts.py`: puts welded steel and aluminum parts from the weld part library on the table
- `models/`: the weld part library, 100 Gazebo models (`weld_part_000` to `weld_part_099`), their textures and a list (`weld_parts.csv`)
- `tools/make_weld_parts.py`: builds the weld part library with the [VoteNet/FeatureNet](https://github.com/thillRobot/votenet/tree/devel) part generator
- `tools/make_hall.py`: builds the hall around the platform: the concrete floor and the corrugated steel walls (`worlds/exampleworld/ground.obj`, `walls.obj`, `knee_wall.obj`, `concrete.png`, `galvanized.png`)
- `tools/make_exampleworld_assets.py`: builds `worlds/exampleworld/` (meshes and textures) from `worlds/exampleworld.dae`
- `tools/make_welding_table.py`: builds the welding table (`worlds/exampleworld/welding_top.obj`, `steel.png` and the `welding_table` model in `worlds/exampleworld.sdf`)

## The scene

`exampleworld.dae` is the original untextured scene. `tools/make_exampleworld_assets.py` splits it into floor, table top, table frame and PC, enlarges the table to 2 x 2 m (`TABLE_SIZE`), adds texture coordinates, and draws tileable textures (wood, floor tiles, brushed metal, plastic). The world uses its floor and PC; the wooden table top and frame it makes are no longer used.

The table is a 48 x 48 in (1.22 x 1.22 m) mobile fixture table, made by `tools/make_welding_table.py` to look like `png_images/welding_table.png` (without the tools on it): a dark steel top and 4" skirt with 5/8" holes on a 2" grid, 3" square legs on red casters with levelling feet, a drawer with a chrome handle at the front, a recessed yellow pegboard with bins below it, an open side (+y) with a post, a shelf and a slotted rack, and a bottom shelf 0.2 m above the platform. Its back edge is at x = 1.5, so the robot stands 0.2 m in from it. The script writes the top and pegboard meshes and the steel texture, and the `welding_table` model between the `BEGIN`/`END welding_table` comments in `exampleworld.sdf`. The holes are only in the visuals; the top collides as a solid box. Run it again after changing its dimensions:

```
cd examplerobot_gazebo && python3 tools/make_welding_table.py
```

**The hall and the look.** The platform and table stand in a 16 x 16 m hall: a concrete floor in 4 m slabs with saw cuts (the platform top is concrete too), and walls of corrugated galvanized steel, 10 m tall, on a 1.2 m concrete knee wall (`tools/make_hall.py`). The corrugations are in the mesh (sine-wave ribs 68 mm apart and 22 mm deep, as on steel siding), so the lights shade them; the texture adds the zinc spangle and rain streaks. From across the hall the fine ribs can show faint moiré. Gazebo's debug grid is off (`<grid>false</grid>`). The Gazebo window lights the scene with global illumination on the GPU (voxel cone tracing, the `GlobalIlluminationVct` plugin in `config/gui.config`): light bounces off the floor, walls and table, so shaded sides are not flat grey. Its panel (collapsed, on the right) turns it off on a slow GPU. Only the window uses it: the robot's cameras render without it, so the demos see the same images as before.

<img src="png_images/examplerobot_hall.png" alt="the robot, the fixture table and weld parts in the hall" width="700"/>

Metals have no reflections: this Gazebo build renders environment maps (`<environment_map>`, or a `<sky>` cubemap) black. So the metal parts are not fully metallic (metalness at most 0.85), and their surface textures (brushing, grinding, mill scale) show the finish.

The PC is on the shelf (the `pose` of its visual and collision in `exampleworld.sdf`). The table top is at z = 1.767 m. If the table or robot moves, update `examplerobot_moveit_config/config/exampleworld.scene` (and `TABLE_TOP_Z` in `scripts/spawn_modelnet.py`) to match.

## ModelNet40 objects

```
ros2 run examplerobot_gazebo spawn_modelnet.py cup                          # first cup of ModelNet40/cup/test
ros2 run examplerobot_gazebo spawn_modelnet.py bottle --index 3 --size 0.2 --x 0.45 --y -0.55
ros2 run examplerobot_gazebo spawn_modelnet.py guitar --index 1 --size 1.4 --flip  # turned upside down
ros2 run examplerobot_gazebo spawn_modelnet.py /path/to/model.off
ros2 run examplerobot_gazebo spawn_modelnet.py bowl --color 0.8 0.05 0.05     # a red bowl (for the visual servoing demo)
```

The dataset is looked for in `$MODELNET40_DIR`, then `$ROS_WS/ModelNet40`. ModelNet meshes have no units, so each object is scaled so its largest side is `--size` metres (default 0.15). The visual uses the full mesh; collisions use its convex hull (so a cup has no hole that physics knows about). Add `--mesh-collision` to collide with the mesh itself, which is slower but lets the gripper close on thin parts, such as an airplane's fuselage (the hull of an airplane is a solid wedge from the nose to the wing tips). The default position is 0.45 m in front of the robot, at (1.10, 0).

## Weld parts

A library of 100 welded steel and aluminum parts, 6 to 18 in (largest side), made from the part generator of [VoteNet/FeatureNet](https://github.com/thillRobot/votenet/tree/devel) (`datasets/trainingpart.py`), the synthetic parts its weld-feature network is trained on: 35 two-plate parts (T and L joints), 35 three-plate parts, 20 pipes on plates (upright or tilted), and 10 single plates with rounded edges. Each has fillet welds where its plates and pipe meet, and one of eight finishes, each with its own roughness and metalness range and surface texture: hot-rolled, cold-rolled, ground and stainless steel; mill-finish, brushed, polished and bead-blasted aluminum.

```
ros2 run examplerobot_gazebo spawn_weld_parts.py --random 5                      # 5 random parts, in free spots on the table
ros2 run examplerobot_gazebo spawn_weld_parts.py --random 3 --type pipe --metal aluminum
ros2 run examplerobot_gazebo spawn_weld_parts.py weld_part_007 --x 0.7 --y 0.2 --yaw 0.5
ros2 run examplerobot_gazebo spawn_weld_parts.py --list                          # type, finish, size and mass of each part
```

<img src="png_images/weld_parts.png" alt="weld parts on the fixture table: plates with ground and brushed finishes, a pipe on a plate with its ring weld" width="700"/>

Each part is a Gazebo model in `models/weld_part_NNN/` (found as `model://weld_part_NNN`: the launch file adds `models/` to `GZ_SIM_RESOURCE_PATH`), so it can also be put in a world file or spawned with `ros_gz_sim create`. It collides as boxes (its plates) and a cylinder (its pipe); the welds are visual only. Its mass and inertia come from those shapes, at 7850 kg/m^3 for steel and 2700 for aluminum (0.5 to 19 kg).

`tools/make_weld_parts.py` runs VoteNet's part generator with random sizes (plates 4 to 15 in long, 1/4 to 5/8 in thick, welds of 1/4 to 3/4 in), keeps the parts whose largest side is 6 to 18 in, and records the pieces it places: plates (`add_plate`), rounded plates (`add_rounded_plate`), weld beads (`add_fillet`: the quarter of a cylinder that lies in the joint) and pipes (`pipe_info`: the tube, and the concave weld around its foot). It needs open3d and a copy of the votenet repository:

```
git clone -b devel https://github.com/thillRobot/votenet.git
python3 -m venv --system-site-packages venv && venv/bin/pip install open3d
cd examplerobot_gazebo && ../venv/bin/python tools/make_weld_parts.py --votenet ../votenet --count 100 --seed 1
```

## Cameras

Each robot has two cameras (640 x 480, 15 Hz). The world files load the `Sensors` system, which renders them.

- wrist camera, on the gripper (`gripper_camera.xacro`): `/camera/image`, `/camera/camera_info`, frame `camera_optical_frame`
- base camera, on top of the robot's first cylinder (on a bracket beside it on examplerobot), turning with the first joint and looking out over the table, 0.5 rad down (`base_camera.xacro`): `/base_camera/image`, `/base_camera/camera_info`, frame `base_camera_optical_frame`

```
ros2 run rqt_image_view rqt_image_view /camera/image
```

The Gazebo window shows both camera views too, in two panels over the top right of the 3D view. The launch file starts Gazebo with `config/gui.config`: Gazebo's default layout, a larger window, and two `ImageDisplay` panels. Each panel can show any Gazebo image topic: press its refresh button, then pick one from its list. Drag a panel by its title bar, or close it with the cross.
