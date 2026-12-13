"""Whether the tool on the robot's flange (a gripper or welding torch, and the wrist camera) would hit the arm.

Gazebo does not stop a robot from moving through itself, so poses are checked here before the arm is sent
to them. (It does stop it on the table: SelfCollision.points gives the arm's points for checks like that.) Both sides are taken from the robot description's <collision> shapes:

  the tool    the links fixed to the arm's last moving link (the flange), e.g. welding_torch and camera_link
  the arm     the links of the moving chain, except the flange link itself: the tool is bolted to it

Each shape is covered with points (about SPACING apart); the clearance between tool and arm is the distance
between the nearest tool point and arm point. Two surfaces that cross have points within about SPACING of
each other, so a clearance above twice SPACING means they do not touch. (A tool shape entirely inside an arm
link, with no surface crossing, would be missed; a path checked in small steps, see path_clearance, cannot get
there without a crossing first.)
"""

import os
import struct
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import cKDTree

from kinematics import Chain, rotation_rpy, transform

SPACING = 0.005  # points are about this far apart on each collision shape [m]
REACH = 0.10     # clearances are measured up to this; anything farther counts as REACH [m]


# ------------------------------------------------------------------ points on shapes

def box_points(size):
    """Points on the surface of a box of this size (x, y, z), centred on the origin."""
    size = np.asarray(size, float)
    points = []
    for axis in range(3):
        u, v = [a for a in range(3) if a != axis]
        nu, nv = (max(2, int(np.ceil(size[a] / SPACING)) + 1) for a in (u, v))
        grid = np.stack(np.meshgrid(np.linspace(-0.5, 0.5, nu), np.linspace(-0.5, 0.5, nv)), -1).reshape(-1, 2)
        for side in (-0.5, 0.5):
            face = np.zeros((len(grid), 3))
            face[:, u], face[:, v], face[:, axis] = grid[:, 0], grid[:, 1], side
            points.append(face * size)
    return np.concatenate(points)


def cylinder_points(radius, length):
    """Points on the surface of a cylinder along z, centred on the origin, ends included."""
    around = max(8, int(np.ceil(2 * np.pi * radius / SPACING)))
    angles = np.linspace(0, 2 * np.pi, around, endpoint=False)
    ring = np.stack([np.cos(angles), np.sin(angles)], -1)
    points = [np.c_[radius * ring, np.full(around, z)]
              for z in np.linspace(-length / 2, length / 2, max(2, int(np.ceil(length / SPACING)) + 1))]
    for r in np.arange(SPACING, radius, SPACING):                      # the two ends, as rings
        for z in (-length / 2, length / 2):
            points.append(np.c_[r * ring, np.full(around, z)])
    return np.concatenate(points)


def stl_triangles(path):
    """The triangles (n x 3 x 3) of an STL file, binary or ASCII."""
    data = open(path, 'rb').read()
    count = struct.unpack('<I', data[80:84])[0] if len(data) >= 84 else 0
    if 84 + 50 * count == len(data):                                    # binary: 50 bytes per triangle
        records = np.frombuffer(data[84:], dtype=np.dtype([('normal', '<f4', 3), ('v', '<f4', (3, 3)),
                                                           ('attribute', '<u2')]))
        return records['v'].astype(float)
    vertices = [line.split()[1:4] for line in data.decode(errors='ignore').splitlines()
                if line.strip().startswith('vertex')]
    return np.array(vertices, float).reshape(-1, 3, 3)


def mesh_points(triangles):
    """Points on a triangle mesh: its corners, and inside each triangle a grid about SPACING apart."""
    a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
    points = [triangles.reshape(-1, 3)]
    longest = np.max([np.linalg.norm(b - a, axis=1), np.linalg.norm(c - a, axis=1),
                      np.linalg.norm(c - b, axis=1)], axis=0)
    steps = np.ceil(longest / SPACING).astype(int)
    for n in np.unique(steps[steps > 1]):                                # triangles bigger than SPACING
        which = steps == n
        i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1))
        keep = i + j <= n                                                # barycentric grid
        s, t = i[keep] / n, j[keep] / n
        points.append((a[which, None] + s[None, :, None] * (b - a)[which, None]
                       + t[None, :, None] * (c - a)[which, None]).reshape(-1, 3))
    # Keep one point in each cube of SPACING: a fine mesh has far more corners than the check needs
    points = np.concatenate(points)
    _, first = np.unique(np.floor(points / SPACING).astype(np.int64), axis=0, return_index=True)
    return points[first]


def find_package_file(uri):
    """The file a package://name/rest URI names (or a file:// URI or plain path)."""
    if uri.startswith('package://'):
        from ament_index_python.packages import get_package_share_directory
        name, rest = uri[len('package://'):].split('/', 1)
        return os.path.join(get_package_share_directory(name), rest)
    return uri[len('file://'):] if uri.startswith('file://') else uri


def link_points(link):
    """Points on all the <collision> shapes of a URDF <link> element, in the link's frame."""
    points = []
    for collision in link.findall('collision'):
        shape = collision.find('geometry')[0]
        if shape.tag == 'box':
            local = box_points([float(v) for v in shape.get('size').split()])
        elif shape.tag == 'cylinder':
            local = cylinder_points(float(shape.get('radius')), float(shape.get('length')))
        elif shape.tag == 'sphere':
            r = float(shape.get('radius'))
            local = cylinder_points(r, 2 * r)    # close enough for a clearance check
        elif shape.tag == 'mesh':
            scale = np.array([float(v) for v in shape.get('scale', '1 1 1').split()])
            local = mesh_points(stl_triangles(find_package_file(shape.get('filename'))) * scale)
        else:
            continue
        origin = collision.find('origin')
        xyz = origin.get('xyz', '0 0 0') if origin is not None else '0 0 0'
        rpy = origin.get('rpy', '0 0 0') if origin is not None else '0 0 0'
        T = transform(rotation_rpy(*map(float, rpy.split())), list(map(float, xyz.split())))
        points.append(local @ T[:3, :3].T + T[:3, 3])
    return np.concatenate(points) if points else np.zeros((0, 3))


# ------------------------------------------------------------------ the check

class SelfCollision:
    def __init__(self, urdf_xml, base_link='base_link', flange_link='wrist3_Link'):
        robot = ET.fromstring(urdf_xml)
        links = {link.get('name'): link for link in robot.findall('link')}
        joints = robot.findall('joint')
        # The tool: every link joined to the flange by fixed joints (and so on, down the tree)
        tool, todo = [], [flange_link]
        while todo:
            parent = todo.pop()
            for joint in joints:
                if joint.find('parent').get('link') == parent and joint.get('type') == 'fixed':
                    tool.append(joint.find('child').get('link'))
                    todo.append(tool[-1])
        flange_chain = Chain(urdf_xml, base_link, flange_link)
        self.names = [joint.name for joint in flange_chain.joints]
        # The tool's points in the flange frame, all together
        self.tool = np.concatenate([link_points(links[name]) @ Chain(urdf_xml, flange_link, name).forward({})[:3, :3].T
                                    + Chain(urdf_xml, flange_link, name).forward({})[:3, 3] for name in tool])
        self.flange = flange_chain
        # The arm: the links of the chain up to the flange, each with its points (in its own frame) in a tree
        arm_links = [base_link] + [joint.child for joint in flange_chain.chain][:-1]
        self.arm = []
        for name in arm_links:
            points = link_points(links[name])
            if len(points):
                chain = Chain(urdf_xml, base_link, name) if name != base_link else None
                self.arm.append((name, chain, cKDTree(points)))

    def clearance(self, q):
        """With the joints at q (a list in the order of self.names, or a dict by name): the distance between
        the tool and the arm [m] (at most REACH), and the arm link that is nearest (None if none is
        within REACH)."""
        angles = q if isinstance(q, dict) else dict(zip(self.names, q))
        T_flange = self.flange.forward(angles)
        tool = self.tool @ T_flange[:3, :3].T + T_flange[:3, 3]           # in the base frame
        nearest, nearest_link = REACH, None
        for name, chain, tree in self.arm:
            T = chain.forward(angles) if chain is not None else np.eye(4)
            local = (tool - T[:3, 3]) @ T[:3, :3]                            # into the link's frame
            distance = tree.query(local, distance_upper_bound=nearest)[0].min()
            if distance < nearest:
                nearest, nearest_link = distance, name
        return nearest, nearest_link

    def points(self, q):
        """The points on the tool and on the arm's moving links (all but base_link) with the joints at q, in
        the base frame: to check them against things around the robot, such as the table it stands on."""
        angles = q if isinstance(q, dict) else dict(zip(self.names, q))
        T_flange = self.flange.forward(angles)
        points = [self.tool @ T_flange[:3, :3].T + T_flange[:3, 3]]
        for name, chain, tree in self.arm:
            if chain is not None:
                T = chain.forward(angles)
                points.append(tree.data @ T[:3, :3].T + T[:3, 3])
        return np.concatenate(points)

    @staticmethod
    def along(q_from, q_to, step=0.02):
        """Joint angles along a straight move in joint space from q_from to q_to (how the arm controller moves
        between two points), every `step` radians of the joint that moves most, both ends included."""
        q_from, q_to = np.asarray(q_from, float), np.asarray(q_to, float)
        count = max(1, int(np.ceil(np.abs(q_to - q_from).max() / step)))
        return [q_from + s * (q_to - q_from) for s in np.linspace(0, 1, count + 1)]

    def path_clearance(self, q_from, q_to, step=0.02):
        """The smallest clearance (and its link) along a straight move in joint space from q_from to q_to."""
        return min((self.clearance(q) for q in self.along(q_from, q_to, step)), key=lambda result: result[0])
