#!/usr/bin/env python3
"""Drop ModelNet40 objects onto the table in the running Gazebo simulation.

  ros2 run examplerobot_gazebo spawn_modelnet.py cup                  # first cup in ModelNet40/cup/test
  ros2 run examplerobot_gazebo spawn_modelnet.py bottle --index 3 --size 0.2 --x 0.38 --y -0.5
  ros2 run examplerobot_gazebo spawn_modelnet.py /path/to/model.off
  ros2 run examplerobot_gazebo spawn_modelnet.py guitar --index 1 --size 1.4 --flip   # upside down

ModelNet40 meshes (.off) have no units or colors. Each object is scaled so its largest side is
--size metres, saved as STL in ~/.cache/examplerobot_modelnet (the mesh for looks, its convex
hull for collisions), and spawned a little above (x, y) on the table. With --mesh-collision the
mesh itself is used for collisions: slower, but parts like an airplane's fuselage can be grasped
(the convex hull of an airplane is a solid wedge from the nose to the wing tips).
The dataset is looked for in $MODELNET40_DIR, then $ROS_WS/ModelNet40.
"""
import argparse
import os
import subprocess

import numpy as np
from scipy.spatial import ConvexHull

TABLE_TOP_Z = 1.767
CACHE = os.path.expanduser('~/.cache/examplerobot_modelnet')
COLORS = [(0.85, 0.33, 0.10), (0.20, 0.45, 0.75), (0.30, 0.65, 0.30), (0.85, 0.70, 0.15), (0.60, 0.30, 0.65)]


def find_off(model, index):
    if model.endswith('.off'):
        return model
    root = os.environ.get('MODELNET40_DIR') or os.path.join(os.environ.get('ROS_WS', os.path.expanduser('~/ws')), 'ModelNet40')
    folder = os.path.join(root, model, 'test')
    files = sorted(f for f in os.listdir(folder) if f.endswith('.off'))
    return os.path.join(folder, files[index % len(files)])


def read_off(path):
    """Vertices and triangles of an OFF file (polygons are split into triangle fans)."""
    tokens = open(path).read().split()
    tokens = tokens[1:] if tokens[0] == 'OFF' else [tokens[0][3:]] + tokens[1:]  # some files write 'OFF123 456 0'
    n_vertices, n_faces = int(tokens[0]), int(tokens[1])
    data = tokens[3:]
    vertices = np.array(data[:3 * n_vertices], float).reshape(-1, 3)
    triangles, i = [], 3 * n_vertices
    for _ in range(n_faces):
        k = int(data[i])
        face = [int(x) for x in data[i + 1:i + 1 + k]]
        triangles += [(face[0], face[j], face[j + 1]) for j in range(1, k - 1)]
        i += 1 + k
    return vertices, np.array(triangles)


def write_stl(path, vertices, triangles):
    corners = vertices[triangles]
    normals = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
    record = np.zeros(len(triangles), dtype=[('normal', '<f4', 3), ('corners', '<f4', (3, 3)), ('attr', '<u2')])
    record['normal'], record['corners'] = normals, corners
    with open(path, 'wb') as f:
        f.write(b'\0' * 80 + np.uint32(len(triangles)).tobytes() + record.tobytes())


def model_sdf(name, mesh, hull, extents, mass, color):
    dx, dy, dz = extents
    ixx, iyy, izz = mass / 12 * (dy**2 + dz**2), mass / 12 * (dx**2 + dz**2), mass / 12 * (dx**2 + dy**2)
    r, g, b = color
    return f"""<sdf version="1.9">
  <model name="{name}">
    <link name="link">
      <inertial>
        <pose>0 0 {dz / 2} 0 0 0</pose>
        <mass>{mass}</mass>
        <inertia><ixx>{ixx}</ixx><iyy>{iyy}</iyy><izz>{izz}</izz></inertia>
      </inertial>
      <visual name="visual">
        <geometry><mesh><uri>file://{mesh}</uri></mesh></geometry>
        <material>
          <ambient>{r} {g} {b} 1</ambient>
          <diffuse>{r} {g} {b} 1</diffuse>
          <specular>0.2 0.2 0.2 1</specular>
          <double_sided>true</double_sided>
        </material>
      </visual>
      <collision name="collision">
        <geometry><mesh><uri>file://{hull}</uri></mesh></geometry>
      </collision>
    </link>
  </model>
</sdf>"""


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('model', help='ModelNet40 category (e.g. cup) or path to an .off file')
    parser.add_argument('--index', type=int, default=0, help='which file of the category (sorted, test split)')
    parser.add_argument('--size', type=float, default=0.15, help='largest side of the object [m]')
    parser.add_argument('--mass', type=float, default=0.3, help='[kg]')
    parser.add_argument('--x', type=float, default=0.85, help='default: 0.45 m in front of the robot')
    parser.add_argument('--y', type=float, default=0.0)
    parser.add_argument('--z', type=float, default=TABLE_TOP_Z + 0.03, help='height of the object bottom')
    parser.add_argument('--yaw', type=float, default=0.0)
    parser.add_argument('--mesh-collision', action='store_true', help='collide with the mesh, not its convex hull')
    parser.add_argument('--color', type=float, nargs=3, metavar=('R', 'G', 'B'), help='0..1 (default: picked from the name)')
    parser.add_argument('--flip', action='store_true', help='turn the object upside down (180 deg about x)')
    args = parser.parse_args()

    path = find_off(args.model, args.index)
    name = os.path.splitext(os.path.basename(path))[0]
    vertices, triangles = read_off(path)
    if args.flip:  # a rotation, not a mirror, so the faces keep their winding
        vertices[:, 1:] *= -1
        name += '_flipped'

    # ModelNet40 is z-up: center the object over its origin, put its bottom at z = 0, and scale it
    low, high = vertices.min(axis=0), vertices.max(axis=0)
    vertices = (vertices - [(low[0] + high[0]) / 2, (low[1] + high[1]) / 2, low[2]]) * args.size / (high - low).max()
    extents = vertices.max(axis=0) - vertices.min(axis=0)

    os.makedirs(CACHE, exist_ok=True)
    mesh, hull = os.path.join(CACHE, name + '.stl'), os.path.join(CACHE, name + '_hull.stl')
    write_stl(mesh, vertices, triangles)
    write_stl(hull, vertices, ConvexHull(vertices, qhull_options='QJ').simplices)

    color = args.color or COLORS[sum(map(ord, name)) % len(COLORS)]
    sdf = model_sdf(name, mesh, mesh if args.mesh_collision else hull, extents, args.mass, color)
    print(f'{path}: {len(triangles)} triangles, {extents.round(3)} m')
    subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-string', sdf, '-name', name, '-allow_renaming', 'true',
                    '-x', str(args.x), '-y', str(args.y), '-z', str(args.z), '-Y', str(args.yaw)], check=True)


if __name__ == '__main__':
    main()
