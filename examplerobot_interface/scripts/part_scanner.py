#!/usr/bin/env python3
"""Learn parts by photographing them with the wrist camera, then recognise unknown parts (few-shot learning,
see few_shot.py for the method).

  ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py robot:=aubo_i10
  ros2 run examplerobot_gazebo spawn_weld_parts.py weld_part_007 --x 0.70 --y 0   # a part on the imaging spot
  ros2 run examplerobot_interface part_scanner.py learn bracket_a     # photograph it, remember it as bracket_a
  ... put another part on the spot, learn it, and so on; then put any part there and:
  ros2 run examplerobot_interface part_scanner.py classify            # which learned part is it?
  ros2 run examplerobot_interface part_scanner.py list                # the learned parts
  ros2 run examplerobot_interface part_scanner.py forget bracket_a

The imaging spot is a point on the table, --spot X Y in the robot's base frame (default 0.6 0: 0.6 m in front
of the robot, (0.70, 0) in the world). The camera photographs a part on it from VIEW_DISTANCE away: once
straight down, and from points on a ring around it, looking down at it from ELEVATION above the table. To
learn a part it takes LEARN_RING pictures around the ring; to classify one, CLASSIFY_RING (fewer, faster).

To put the camera at a viewpoint the arm needs joint angles that give that camera pose: inverse kinematics,
solved numerically from the URDF (solve_ik). Then it sends them to the arm's trajectory controller, waits
until the arm is there and still, and keeps the next camera image. A pose is only used if the arm is not in
the picture (arm_blocks_view) and nothing hits anything, there and on the way (move_problem): the tool and
the arm (self_collision.py), and the arm or tool and the table or the part.
"""
import argparse
import os

import numpy as np
import rclpy
from PIL import Image as PILImage
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

import few_shot
from kinematics import Chain, rotation_rpy, transform
from self_collision import SelfCollision, find_package_file, link_points, stl_triangles

VIEW_DISTANCE = 0.70       # camera to the middle of the imaging spot [m]
ELEVATION = np.radians(50)  # the ring's viewpoints look down at the spot from this angle above the table
LEARN_RING = 8             # pictures around the ring when learning a part (and one straight down) ...
CLASSIFY_RING = 4          # ... and when classifying one
JOINT_SPEED = 0.6          # the fastest joint moves at most this fast between viewpoints [rad/s]
SETTLE = 0.6               # wait this long after arriving, for the arm to be still [s]
IK_RESTARTS = 20           # random starting points to try when inverse kinematics fails from the usual ones
ARM_RADIUS = 0.12          # the arm's links count as this thick when checking that they do not block the view [m]
                           # (the line through the joints is not the middle of the links; a pose where the
                           # forearm filled the picture needed 0.093 to be caught)
MIN_CLEARANCE = 0.015      # the tool must stay this far from the arm, at a viewpoint and moving to it [m]
MIN_HEIGHT = 0.03          # ... and the arm and tool this far above the table the robot stands on [m]
PART_ZONE = (0.27, 0.30)   # ... and out of a cylinder this wide (radius) and high around the part [m]
                           # (the weld parts reach out 0.256 and up 0.27; they may be 3 cm off centre)
CAMERA_FOV, CAMERA_WIDTH = 1.2, 640  # the wrist camera's horizontal field of view [rad] and width [pixels]
CROP_ANGLE = np.arctan(few_shot.CROP / CAMERA_WIDTH * np.tan(CAMERA_FOV / 2))  # half the crop's view [rad]
TOOL_GREY = (124, 116, 104)  # what the tool in the picture is painted over with: the average ImageNet colour
TOOL_MARGIN = 4              # pixels added around the tool's outline, for its shading and edges


# ------------------------------------------------------------------ viewpoints: where the camera goes

def look_at(eye, target):
    """The pose (4x4) of a camera at eye looking at target, in the ROS camera convention: z forward (the
    viewing direction), x to the right in the image, y down in the image. Its x axis is kept level, so
    the picture is not tilted sideways."""
    z = (target - eye) / np.linalg.norm(target - eye)
    x = np.cross(z, [0.0, 0.0, 1.0])
    if np.linalg.norm(x) < 1e-6:          # looking straight down: any level x will do
        x = np.array([0.0, 1.0, 0.0])
    x /= np.linalg.norm(x)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, np.cross(z, x), z, eye
    return T


def viewpoints(spot, ring):
    """Camera poses for photographing a part at spot (x, y, z of the table top, base frame): straight down
    first, then ring of them evenly around it. Also says which are straight down (few_shot turns those)."""
    poses = [look_at(spot + [0, 0, VIEW_DISTANCE], spot)]
    for azimuth in np.linspace(0, 2 * np.pi, ring, endpoint=False):
        direction = [np.cos(ELEVATION) * np.cos(azimuth), np.cos(ELEVATION) * np.sin(azimuth), np.sin(ELEVATION)]
        poses.append(look_at(spot + VIEW_DISTANCE * np.array(direction), spot))
    return poses, [True] + [False] * ring


# ------------------------------------------------------------------ inverse kinematics

def rotation_error(R_goal, R):
    """The rotation that takes R to R_goal, as a vector: along its axis, as long as its angle (the
    logarithm of R_goal R^T). Used as the angular error in solve_ik."""
    E = R_goal @ R.T
    angle = np.arccos(np.clip((np.trace(E) - 1) / 2, -1, 1))
    if angle < 1e-9:
        return np.zeros(3)
    if angle > np.pi - 1e-3:              # half a turn: sin(angle) ~ 0, so read the axis off E + I instead
        axis = np.sqrt(np.clip((np.diag(E) + 1) / 2, 0, None))
        k = np.argmax(axis)               # fix the signs relative to the largest component
        axis = (E[:, k] + np.eye(3)[:, k]) / (2 * axis[k])
        return angle * axis / np.linalg.norm(axis)
    vee = np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]])
    return angle * vee / (2 * np.sin(angle))


def solve_ik(chain, q, T_goal, lower, upper, damping=0.05, iterations=300):
    """Joint angles that put the chain's tip at the pose T_goal, starting from q, or None. Each step moves
    the joints by damped least squares toward the remaining error e = [position error; rotation error]:

        dq = J^T (J J^T + damping^2 I)^-1 e     (J: the 6 x n Jacobian at q)

    which is the smallest joint move that removes the error, damped so it stays small near singular poses.
    Joint limits are applied after every step."""
    names = [joint.name for joint in chain.joints]
    for _ in range(iterations):
        by_name = dict(zip(names, q))
        T = chain.forward(by_name)
        e = np.concatenate([T_goal[:3, 3] - T[:3, 3], rotation_error(T_goal[:3, :3], T[:3, :3])])
        if np.linalg.norm(e[:3]) < 1e-3 and np.linalg.norm(e[3:]) < 2e-3:  # within 1 mm and 0.1 degree
            return q
        J = chain.jacobian(by_name)
        dq = J.T @ np.linalg.solve(J @ J.T + damping ** 2 * np.eye(6), e)
        dq *= min(1.0, 0.2 / np.abs(dq).max())   # at most 0.2 rad per step, so it does not overshoot
        q = np.clip(q + dq, lower, upper)
    return None


# ------------------------------------------------------------------ is the arm in the way?

def arm_blocks_view(chain, q, spot):
    """Whether, with the joints at q, some of the arm is between the camera and the part on the spot. The arm
    is taken as the line segments joining its joint frames, ARM_RADIUS thick (its links are about that
    round). What the classifier sees is a cone: from the camera, along its viewing direction, CROP_ANGLE
    wide on each side (the middle square of the picture). A point of the arm blocks the view if it is in
    front of the camera, nearer than the spot, and within the cone, widened by the angle that ARM_RADIUS
    takes up at its distance."""
    frames, tip = chain.frames(dict(zip([joint.name for joint in chain.joints], q)))
    camera, viewing = tip[:3, 3], tip[:3, 2]      # the optical frame's z axis is the viewing direction
    arm = [T[:3, 3] for _, T in frames]
    spot_distance = np.linalg.norm(spot - camera)
    for a, b in zip(arm[:-1], arm[1:]):
        points = a + np.linspace(0, 1, 50)[:, None] * (b - a)    # along the segment
        offset = points - camera
        depth = offset @ viewing                                   # how far in front of the camera
        distance = np.linalg.norm(offset, axis=1)
        in_front = (depth > 0.03) & (depth < spot_distance)       # (not the camera's own mount)
        angle = np.arccos(np.clip(depth / np.maximum(distance, 1e-9), -1, 1))
        if np.any(in_front & (angle < CROP_ANGLE + np.arctan(ARM_RADIUS / np.maximum(distance, 1e-9)))):
            return True
    return False


def obj_triangles(path):
    """The triangles (n x 3 x 3) of a Wavefront OBJ file; polygons are split into triangles."""
    vertices, triangles = [], []
    for line in open(path):
        words = line.split()
        if words and words[0] == 'v':
            vertices.append([float(v) for v in words[1:4]])
        elif words and words[0] == 'f':
            corners = [int(word.split('/')[0]) - 1 for word in words[1:]]   # "v/vt/vn", counted from 1
            triangles += [[corners[0], corners[k], corners[k + 1]] for k in range(1, len(corners) - 1)]
    return np.array(vertices)[np.array(triangles)]


def tool_mask(urdf_xml, width, height, fov=CAMERA_FOV):
    """Which pixels of the wrist camera's pictures show the tool (e.g. the welding torch's nozzle), as a
    PIL mask (255 = tool). The tool is fixed to the camera's mount, so it is in the same place in every
    picture; it says nothing about the part, but would make every part look a little alike. The tool links
    are the links fixed to the arm's flange, except the camera's own; their <visual> meshes (and shapes) are
    projected through the pinhole camera model: a point (x, y, z) in the optical frame is at pixel
    (cx + f x / z, cy + f y / z), with f = (width / 2) / tan(fov / 2)."""
    from PIL import ImageDraw, ImageFilter
    import xml.etree.ElementTree as ET
    robot = ET.fromstring(urdf_xml)
    links = {link.get('name'): link for link in robot.findall('link')}
    joints = robot.findall('joint')
    children = {}
    for joint in joints:
        if joint.get('type') == 'fixed':
            children.setdefault(joint.find('parent').get('link'), []).append(joint.find('child').get('link'))
    camera_body = next(j.find('parent').get('link') for j in joints
                       if j.find('child').get('link') == 'camera_optical_frame')
    flange = Chain(urdf_xml, 'base_link', 'camera_optical_frame').joints[-1].child
    tool, todo = [], [flange]          # the flange and what is fixed to it, but not the camera body and below
    while todo:
        name = todo.pop()
        if name != camera_body:
            tool.append(name)
            todo += children.get(name, [])

    f, cx, cy = width / 2 / np.tan(fov / 2), width / 2, height / 2
    T_camera = Chain(urdf_xml, flange, 'camera_optical_frame').forward({})
    mask = PILImage.new('L', (width, height), 0)
    draw = ImageDraw.Draw(mask)
    for name in tool:
        T_link = Chain(urdf_xml, flange, name).forward({}) if name != flange else np.eye(4)
        to_camera = np.linalg.inv(T_camera) @ T_link
        for visual in links[name].findall('visual'):
            shape = visual.find('geometry')[0]
            origin = visual.find('origin')
            xyz = origin.get('xyz', '0 0 0') if origin is not None else '0 0 0'
            rpy = origin.get('rpy', '0 0 0') if origin is not None else '0 0 0'
            T = to_camera @ transform(rotation_rpy(*map(float, rpy.split())), list(map(float, xyz.split())))
            if shape.tag == 'mesh':
                path = find_package_file(shape.get('filename'))
                triangles = obj_triangles(path) if path.lower().endswith('.obj') else stl_triangles(path)
                triangles = triangles * np.array([float(v) for v in shape.get('scale', '1 1 1').split()])
            else:                      # a box, cylinder or sphere: its points, drawn as small triangles
                points = link_points(ET.fromstring(f'<link><collision>{ET.tostring(visual.find("geometry")).decode()}'
                                                   '</collision></link>'))
                triangles = np.repeat(points[:, None], 3, axis=1)
            points = triangles.reshape(-1, 3) @ T[:3, :3].T + T[:3, 3]
            z = points[:, 2].reshape(-1, 3)
            pixels = np.c_[cx + f * points[:, 0] / points[:, 2], cy + f * points[:, 1] / points[:, 2]]
            for corners, depth in zip(pixels.reshape(-1, 3, 2), z):
                if depth.min() > 0.02:  # in front of the camera (behind it is out of view)
                    draw.polygon([tuple(c) for c in corners], fill=255, outline=255)
    return mask.filter(ImageFilter.MaxFilter(2 * TOOL_MARGIN + 1))


def move_problem(collision, q_from, q_to, spot):
    """Why the straight move in joint space from q_from to q_to would hit something (the tool hitting the
    arm, or the arm or tool hitting the table or the part on the spot), or None if it is clear. Gazebo would
    stop the arm on the table or the part, short of the viewpoint; it would let the tool go through the arm."""
    radius, height = PART_ZONE
    for q in collision.along(q_from, q_to)[1:]:    # (not q_from: the arm is there already)
        if collision.clearance(q)[0] < MIN_CLEARANCE:
            return 'the tool would hit the arm'
        points = collision.points(q)
        if points[:, 2].min() < MIN_HEIGHT:
            return 'the arm would hit the table'
        near = np.hypot(points[:, 0] - spot[0], points[:, 1] - spot[1]) < radius
        if np.any(points[near, 2] < spot[2] + height):
            return 'the arm would hit the part'
    return None


# ------------------------------------------------------------------ the node

class PartScanner(Node):
    def __init__(self):
        super().__init__('part_scanner')
        self.chain = None      # base_link -> camera_optical_frame, from the robot description
        self.q = {}            # the latest joint angles, by name
        self.image = None      # the latest wrist camera image (a PIL image) ...
        self.image_count = 0   # ... and how many have arrived
        self.tool_mask = None  # the pixels that show the tool (see tool_mask), made with the first picture
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/robot_description', self.on_description, latched)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(Image, '/camera/image', self.on_image, 1)
        self.command = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 1)

    def on_description(self, msg):
        self.description = msg.data
        self.chain = Chain(msg.data, 'base_link', 'camera_optical_frame')
        self.collision = SelfCollision(msg.data)
        self.names = [joint.name for joint in self.chain.joints]
        self.lower = np.array([joint.lower for joint in self.chain.joints])
        self.upper = np.array([joint.upper for joint in self.chain.joints])

    def on_joints(self, msg):
        self.q.update(zip(msg.name, msg.position))

    def on_image(self, msg):
        rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)  # rows may be padded
        self.image = PILImage.fromarray(rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3).copy())
        self.image_count += 1

    def wait_until(self, condition, timeout):
        """Handle messages until condition() is true; False if timeout seconds pass first."""
        end = self.get_clock().now().nanoseconds * 1e-9 + timeout
        while not condition():
            if self.get_clock().now().nanoseconds * 1e-9 > end:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    def joint_angles(self):
        return np.array([self.q[name] for name in self.names])

    def wait_for_robot(self):
        ready = self.wait_until(lambda: self.chain is not None and self.image is not None
                                and all(name in self.q for name in self.names), 30.0)
        if not ready:
            raise RuntimeError('no robot description, joint states or wrist camera image: is the simulation running?')

    def move_to(self, q_goal):
        """Send the arm to q_goal, wait until it is there and still, and return the next camera image, with
        the tool painted over in grey; None if it does not get there (a picture from the wrong place would be
        learned as the part)."""
        duration = max(1.5, np.abs(q_goal - self.joint_angles()).max() / JOINT_SPEED)
        point = JointTrajectoryPoint(positions=q_goal.tolist(), velocities=[0.0] * len(q_goal))
        point.time_from_start.sec, point.time_from_start.nanosec = int(duration), int(duration % 1 * 1e9)
        self.command.publish(JointTrajectory(joint_names=self.names, points=[point]))
        arrived = self.wait_until(lambda: np.abs(self.joint_angles() - q_goal).max() < 0.005, duration + 5.0)
        if not arrived:
            return None
        settled = self.get_clock().now().nanoseconds * 1e-9 + SETTLE
        self.wait_until(lambda: self.get_clock().now().nanoseconds * 1e-9 > settled, SETTLE + 1.0)
        count = self.image_count
        self.wait_until(lambda: self.image_count > count, 5.0)   # an image taken after the arm stopped
        image = self.image.copy()
        if self.tool_mask is None or self.tool_mask.size != image.size:
            self.tool_mask = tool_mask(self.description, *image.size)
        image.paste(TOOL_GREY, mask=self.tool_mask)
        return image

    def photograph(self, spot, ring):
        """Pictures of the part on the spot: straight down, then ring around it. Viewpoints the arm cannot
        reach, or only with itself in the picture or the tool hitting it, are left out. Returns the pictures
        and which of them are straight down."""
        self.wait_for_robot()
        poses, straight_down = viewpoints(spot, ring)
        images, kept = [], []
        seeds = [self.joint_angles()]   # where solve_ik may start: the angles of earlier viewpoints
        rng = np.random.default_rng(0)
        for i, (T_goal, down) in enumerate(zip(poses, straight_down)):
            # Start from the last viewpoint's angles, so the arm moves little. The solver can get stuck short
            # of a pose the arm can reach (a local minimum, or a joint at its limit), and a solution may put
            # the arm in front of the camera or the tool into the arm; then start it from earlier viewpoints'
            # angles, then from random angles: different starts end in different arm configurations.
            random_seeds = [rng.uniform(self.lower, self.upper) for _ in range(IK_RESTARTS)]
            why = 'out of reach'
            for seed in seeds[::-1] + random_seeds:
                q_goal = solve_ik(self.chain, seed, T_goal, self.lower, self.upper)
                if q_goal is None:
                    continue
                if arm_blocks_view(self.chain, q_goal, spot):
                    why = 'the arm would block the view'
                else:
                    problem = move_problem(self.collision, self.joint_angles(), q_goal, spot)  # there or on the way
                    if problem is None:
                        break
                    why = problem
            else:
                self.get_logger().info(f'viewpoint {i + 1}/{len(poses)}: {why}, skipped')
                continue
            image = self.move_to(q_goal)
            if image is None:
                error = self.joint_angles() - q_goal
                worst = int(np.argmax(np.abs(error)))
                self.get_logger().warn(f'viewpoint {i + 1}/{len(poses)}: the arm did not get there ({self.names[worst]} '
                                       f'{np.degrees(error[worst]):+.1f} deg off), skipped')
                continue
            images.append(image)
            kept.append(down)
            seeds.append(q_goal)
            self.get_logger().info(f'picture {len(images)} (viewpoint {i + 1}/{len(poses)})')
        if not images:
            raise RuntimeError('no viewpoint is in reach: move the imaging spot (--spot)')
        return images, kept


# ------------------------------------------------------------------ learn, classify

def learn(scanner, library, embedder, name, spot):
    images, straight_down = scanner.photograph(spot, LEARN_RING)
    pictures = few_shot.support_pictures(images, straight_down)
    library.learn(name, embedder(pictures), pictures)
    print(f'learned {name}: {len(images)} pictures, {len(pictures)} with the turned ones')
    return images


def classify(scanner, library, embedder, spot, threshold):
    if not library.parts:
        raise RuntimeError('no parts learned yet: use learn first')
    images, _ = scanner.photograph(spot, CLASSIFY_RING)
    name, ranking = library.classify(embedder([few_shot.crop(image) for image in images]), threshold)
    for part, score in ranking[:5]:
        print(f'  {part:24s} {score:.3f}')
    print(f'it is {name}' if name else f'unknown part (no learned part scores {threshold} or more)')
    return name, ranking, images


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('action', choices=['learn', 'classify', 'list', 'forget'])
    parser.add_argument('name', nargs='?', help='the part to learn or forget')
    parser.add_argument('--library', default=os.path.expanduser('~/.ros/part_library'), help='where learned parts are kept')
    parser.add_argument('--spot', type=float, nargs=2, default=[0.6, 0.0], metavar=('X', 'Y'),
                        help='the imaging spot on the table, in the robot base frame [m]')
    parser.add_argument('--threshold', type=float, default=few_shot.DEFAULT_THRESHOLD,
                        help='a best score below this means an unknown part')
    args = parser.parse_args()
    if args.action in ('learn', 'forget') and not args.name:
        parser.error(f'{args.action} needs a part name')

    library = few_shot.PartLibrary(args.library, few_shot.Embedder.name)
    if args.action == 'list':
        for name, features in library.parts.items():
            print(f'{name:24s} {len(features)} pictures')
        return
    if args.action == 'forget':
        library.forget(args.name)
        return

    embedder = few_shot.Embedder()
    rclpy.init()
    scanner = PartScanner()
    spot = np.array([args.spot[0], args.spot[1], 0.0])  # the robot stands on the table top: z = 0 there
    try:
        if args.action == 'learn':
            learn(scanner, library, embedder, args.name, spot)
        else:
            classify(scanner, library, embedder, spot, args.threshold)
    finally:
        scanner.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
