# AUBO i10 meshes

Copied from `aubo_description/meshes/aubo_i10` in [AuboRobot/aubo_robot](https://github.com/AuboRobot/aubo_robot)
(branch `Noetic`, commit `32210c0b465bc4eef4de01a0917a878c3b24e799`), under the BSD license in `LICENSE`.
One change: the orange materials of the `.DAE` files are a brighter orange (diffuse 1.0 0.3 0.0, was about
0.91 0.52 0.0); the black caps and grey base and flange are as they were.
`.DAE` files are the visuals, `.STL` files the collisions. The kinematics and inertias in
`urdf/aubo_i10.xacro` come from `aubo_description/urdf/aubo_i10.urdf` in the same repository.
