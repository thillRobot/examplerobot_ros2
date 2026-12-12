"""Forward kinematics and the Jacobian of a serial chain read from a URDF, with numpy only.

    chain = Chain(urdf_xml, 'base_link', 'end_effector')
    T = chain.forward(q)      # 4x4 pose of 'end_effector' in 'base_link' for joint positions q
    J = chain.jacobian(q)     # 6 x n: [linear; angular] velocity of the tip per joint velocity

q is a dict {joint name: position}; chain.joints lists the chain's moving joints in order.
"""
import xml.etree.ElementTree as ET

import numpy as np


def rotation_rpy(roll, pitch, yaw):
    """URDF rpy: fixed-axis rotations about x, then y, then z."""
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def rotation_axis_angle(axis, angle):
    """Rodrigues' formula: rotation by angle about the unit vector axis."""
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


def transform(rotation=np.eye(3), translation=(0, 0, 0)):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = rotation, translation
    return T


class Joint:
    """One URDF joint: a fixed transform from the parent link (origin), then a motion about/along axis."""

    def __init__(self, element):
        self.name, self.type = element.get('name'), element.get('type')
        self.child = element.find('child').get('link')   # the link the joint moves
        origin = element.find('origin')
        xyz = origin.get('xyz', '0 0 0') if origin is not None else '0 0 0'
        rpy = origin.get('rpy', '0 0 0') if origin is not None else '0 0 0'
        self.origin = transform(rotation_rpy(*map(float, rpy.split())), list(map(float, xyz.split())))
        axis = element.find('axis')
        self.axis = np.array(list(map(float, axis.get('xyz').split())) if axis is not None else [1.0, 0, 0])
        self.axis /= np.linalg.norm(self.axis)
        limit = element.find('limit')
        self.lower = float(limit.get('lower', -np.pi)) if limit is not None else -np.pi
        self.upper = float(limit.get('upper', np.pi)) if limit is not None else np.pi
        self.moves = self.type in ('revolute', 'continuous', 'prismatic')

    def motion(self, position):
        """The transform the joint adds at this position (after its origin)."""
        if self.type in ('revolute', 'continuous'):
            return transform(rotation_axis_angle(self.axis, position))
        if self.type == 'prismatic':
            return transform(translation=self.axis * position)
        return np.eye(4)


class Chain:
    """The joints from base_link to tip_link, in order."""

    def __init__(self, urdf_xml, base_link, tip_link):
        robot = ET.fromstring(urdf_xml)
        # Only the robot's own <joint> elements: a <gazebo> block may contain joints for Gazebo alone
        joint_to_child = {j.find('child').get('link'): j for j in robot.findall('joint')}
        chain, link = [], tip_link
        while link != base_link:
            element = joint_to_child[link]  # KeyError: tip_link is not below base_link
            chain.append(Joint(element))
            link = element.find('parent').get('link')
        self.chain = chain[::-1]
        self.joints = [j for j in self.chain if j.moves]

    def frames(self, q):
        """For each joint: its frame (after its origin, before its motion) in the base, and the tip's pose."""
        T, frames = np.eye(4), []
        for joint in self.chain:
            T = T @ joint.origin
            frames.append((joint, T))
            T = T @ joint.motion(q.get(joint.name, 0.0))
        return frames, T

    def forward(self, q):
        return self.frames(q)[1]

    def jacobian(self, q):
        """Geometric Jacobian in the base frame. Column i is the tip's velocity [v; w] when joint i moves
        at unit speed: a revolute joint about axis z through point p gives v = z x (tip - p), w = z;
        a prismatic joint along z gives v = z, w = 0."""
        frames, tip = self.frames(q)
        columns = []
        for joint, T in frames:
            if not joint.moves:
                continue
            z, p = T[:3, :3] @ joint.axis, T[:3, 3]
            if joint.type == 'prismatic':
                columns.append(np.concatenate([z, np.zeros(3)]))
            else:
                columns.append(np.concatenate([np.cross(z, tip[:3, 3] - p), z]))
        return np.column_stack(columns)
