#!/usr/bin/env python3
"""Visual servoing: keep the gripper above a red bowl, using only two cameras, their calibration (camera_info),
the joint angles and the robot's kinematics (its URDF).

  ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py robot:=aubo_i10
  ros2 run examplerobot_gazebo spawn_modelnet.py bowl --color 0.8 0.05 0.05 --x 0.85 --y 0.15
  ros2 launch examplerobot_interface visual_servo.launch.py robot:=aubo_i10

The arm first moves to a pose where the wrist camera looks down at the table. Then, for every frame of
a camera:
  1. find the bowl:    the centre (u, v) of the red pixels
  2. locate the bowl:  the camera's pose (forward kinematics of the joint angles) and the pixel's ray
                       (camera_info) give a line; it meets the table top at the bowl
and for every wrist camera frame:
  3. move:             a velocity toward a goal, turned into joint velocities with the Jacobian, sent to
                       the arm's trajectory controller. The goal depends on which camera sees the bowl:
       the wrist camera (on the gripper) sees it:  the point above the bowl (eye-in-hand servoing)
       it does not, but a camera saw it before:    the wrist camera high above where it was last seen, by
                                                   either camera (the base camera is on the first link)
       no camera has seen it:                      turn the first joint back and forth to look around
It never knows where the bowl is except through the cameras, so it follows the bowl when the bowl moves.
How it works, step by step: README.md, 'Visual servoing demo'.
"""
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from kinematics import Chain

DOWN = np.array([0.0, 0.0, -1.0])


# ------------------------------------------------------------------ 1. find the bowl in the image

def find_red_pixels(rgb):
    """Mask of the red pixels: red clearly above black, green and blue at most half of red, and about
    equal to each other. Ratios, not fixed values, so it works in light and shade (the brightly lit
    parts of the bowl have green and blue at 0.3-0.4 of red). Orange has green well above blue, and
    purple has blue above red, so neither counts."""
    r, g, b = (rgb[..., i].astype(float) for i in range(3))
    return (r > 60) & (np.maximum(g, b) < 0.5 * r) & (np.abs(g - b) < 0.15 * r)


def centre_of(mask, min_pixels=100):
    """(u, v): the mean column and row of the mask's pixels, or None if there are too few to trust."""
    rows, cols = np.nonzero(mask)
    if len(rows) < min_pixels:
        return None
    return cols.mean(), rows.mean()


# ------------------------------------------------------------------ 2. where is it on the table

def pixel_ray(u, v, K):
    """Direction (in the camera's optical frame: z forward, x right, y down) of the ray through
    pixel (u, v), from the pinhole model u = fx x/z + cx, v = fy y/z + cy."""
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    return np.array([(u - cx) / fx, (v - cy) / fy, 1.0])


def meet_plane(origin, direction, height):
    """The point where the ray origin + s * direction (s > 0) meets the plane z = height, or None."""
    if direction[2] >= -1e-6:  # level with the plane or pointing up: they never meet
        return None
    s = (height - origin[2]) / direction[2]
    return origin + s * direction if s > 0 else None


# ------------------------------------------------------------------ 3. move toward the goal

def tool_velocity(T_tool, goal, gain, max_speed, turn_gain):
    """The tool's desired linear velocity (toward goal, at most max_speed) and angular velocity
    (turning its z axis toward straight down; the cross product of the two axes is the axis to turn
    about, and its length is the sine of the angle between them)."""
    error = goal - T_tool[:3, 3]
    v = gain * error
    if np.linalg.norm(v) > max_speed:
        v *= max_speed / np.linalg.norm(v)
    w = turn_gain * np.cross(T_tool[:3, 2], DOWN)
    return v, w, error


def joint_velocities(J, T_tool, v, w, damping):
    """Joint velocities that give the tool velocity (v, w), solved by damped least squares.

    Only 5 of the 6 tool velocities are asked for: the turn about the tool's own axis is left free
    (a gripper pointing down works at any angle about the vertical). So the angular part is written
    in the tool frame and its z row is dropped. Damping keeps the solution small near singular poses."""
    R = T_tool[:3, :3]
    A = np.vstack([J[:3], (R.T @ J[3:])[:2]])        # 5 x n: linear rows, then tool-x and tool-y turn rows
    b = np.concatenate([v, (R.T @ w)[:2]])
    return A.T @ np.linalg.solve(A @ A.T + damping ** 2 * np.eye(5), b)


# ------------------------------------------------------------------ the node

class VisualServo(Node):
    def __init__(self):
        super().__init__('visual_servo')
        p = {name: self.declare_parameter(name, default).value for name, default in [
            ('base_link', 'base_link'), ('tool_link', 'end_effector'),
            ('camera_frame', 'camera_optical_frame'), ('base_camera_frame', 'base_camera_optical_frame'),
            ('look_distance', 0.55),   # start pose: tool this far in front of the base [m] ...
            ('look_height', 0.45),     # ... and this high above the table, pointing down [m]
            ('hover_height', 0.20),    # goal: the tool this high above the table, over the bowl [m]
            ('bowl_height', 0.03),     # the height of the bowl's visible centre above the table [m]
            ('gain', 1.5),             # [1/s]: speed toward the goal per metre of error
            ('max_speed', 0.15),       # [m/s]
            ('turn_gain', 2.0),        # [1/s]
            ('max_joint_speed', 0.6),  # [rad/s]
            ('damping', 0.05),
            ('lookahead', 0.15),       # each command is where the joints should be this much later [s]
            ('max_lead', 0.3),         # the command may run at most this far ahead of the joint angles [rad]
            ('search_range', 1.4),     # looking around: the first joint turns this far either way of 0 [rad] ...
            ('search_speed', 0.3),     # ... at this speed [rad/s]
        ]}
        self.p = p
        self.tool = self.camera = self.base_camera = None  # kinematic chains, from the robot description
        self.q = {}                                        # joint name -> latest position
        self.K = self.base_K = None                        # camera matrices
        self.phase, self.phase_end = 'waiting', None
        self.stage = None                # which camera the arm is following (see servo_step)
        self.arrived = False
        self.last_seen = None            # where a camera last saw the bowl, in the base frame
        self.search_direction = 1.0
        self.command_q, self.last_send = None, None  # the position command, integrated from joint velocities

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/robot_description', self.on_description, latched)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_camera_info, 1)
        self.create_subscription(CameraInfo, '/base_camera/camera_info', self.on_base_camera_info, 1)
        self.create_subscription(Image, '/camera/image', self.on_image, 1)
        self.create_subscription(Image, '/base_camera/image', self.on_base_image, 1)
        self.command = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 1)
        self.debug = self.create_publisher(Image, '~/debug_image', 1)
        self.base_debug = self.create_publisher(Image, '~/base_debug_image', 1)
        self.get_logger().info('waiting for the robot description, joint states and cameras')

    # ---- inputs

    def on_description(self, msg):
        p = self.p
        self.tool = Chain(msg.data, p['base_link'], p['tool_link'])
        self.camera = Chain(msg.data, p['base_link'], p['camera_frame'])
        self.base_camera = Chain(msg.data, p['base_link'], p['base_camera_frame'])  # turns with the first joint
        self.joints = [j.name for j in self.tool.joints]  # the arm's joints, base to tool
        self.limits = np.array([[j.lower, j.upper] for j in self.tool.joints])

    def on_joints(self, msg):
        self.q.update(zip(msg.name, msg.position))

    def on_camera_info(self, msg):
        self.K = np.array(msg.k).reshape(3, 3)

    def on_base_camera_info(self, msg):
        self.base_K = np.array(msg.k).reshape(3, 3)

    def ready(self):
        return (self.tool is not None and self.K is not None and self.base_K is not None
                and all(j in self.q for j in self.joints))

    def on_image(self, msg):
        """Wrist camera frames drive the loop: the start pose first, then a servo step per frame."""
        if not self.ready():
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0.0:  # the simulation clock has not arrived yet
            return
        if self.phase == 'waiting':
            self.go_to_start_pose(now)
        elif self.phase == 'moving to start' and now > self.phase_end:
            self.phase = 'servoing'
            self.command_q, self.last_send = self.joint_angles(), now
            self.get_logger().info('servoing: looking for the red bowl')
        elif self.phase == 'servoing':
            self.servo_step(rgb_of(msg), msg.header)

    def on_base_image(self, msg):
        """Base camera frames only update where the bowl was last seen, for servo_step to use."""
        if not self.ready() or self.phase != 'servoing':
            return
        rgb = rgb_of(msg)
        mask = find_red_pixels(rgb)
        pixel = centre_of(mask)
        publish_debug_image(self.base_debug, rgb, mask, pixel, msg.header)
        if pixel is not None:
            bowl = self.locate(self.base_camera, self.base_K, pixel, self.joint_angles())
            if bowl is not None:
                self.last_seen = bowl

    # ---- the visual servo loop, once per wrist camera frame

    def joint_angles(self):
        return np.array([self.q[j] for j in self.joints])

    def locate(self, camera, K, pixel, q):
        """2. Where the bowl is: the ray through the pixel, from the camera's pose (forward kinematics of
        the joint angles q), meets the plane of the bowl. In the base frame, or None."""
        T_camera = camera.forward(dict(zip(self.joints, q)))
        ray = T_camera[:3, :3] @ pixel_ray(*pixel, K)  # in the base frame
        return meet_plane(T_camera[:3, 3], ray, self.p['bowl_height'])

    def servo_step(self, rgb, header):
        p = self.p
        q = self.joint_angles()

        # 1. and 2.: find the bowl in the wrist camera's image, and locate it on the table
        mask = find_red_pixels(rgb)
        pixel = centre_of(mask)
        publish_debug_image(self.debug, rgb, mask, pixel, header)
        bowl = self.locate(self.camera, self.K, pixel, q) if pixel is not None else None

        # 3. choose the goal by which camera sees the bowl
        if bowl is not None:                    # the wrist camera sees it: hover above the bowl
            self.last_seen = bowl
            self.set_stage('wrist camera', 'the wrist camera sees the bowl: moving above it')
            goal = np.array([bowl[0], bowl[1], p['hover_height']])
        elif self.last_seen is not None:        # it does not: look from high above where it was last seen
            seen = self.last_seen
            self.set_stage('last seen', f'the wrist camera does not see the bowl: moving it above where the bowl '
                                        f'was last seen, near {np.round(seen[:2], 2)}')
            goal = np.array([seen[0], seen[1], p['look_height']])
        else:                                   # no camera has seen it: turn the first joint to look around
            self.set_stage('search', 'neither camera sees the bowl: turning the first joint to look for it')
            self.send(q, self.search_velocity(q))
            return

        # ... and move the tool toward it
        q_by_name = dict(zip(self.joints, q))
        T_tool = self.tool.forward(q_by_name)
        v, w, error = tool_velocity(T_tool, goal, p['gain'], p['max_speed'], p['turn_gain'])
        q_dot = joint_velocities(self.tool.jacobian(q_by_name), T_tool, v, w, p['damping'])
        fastest = np.abs(q_dot).max()
        if fastest > p['max_joint_speed']:
            q_dot *= p['max_joint_speed'] / fastest  # slow all joints alike, so the direction stays the same
        self.send(q, q_dot)

        distance = np.linalg.norm(error)
        if self.stage == 'last seen' and distance < 0.02:
            self.last_seen = None  # got there, and the wrist camera still sees nothing: it is not there
        if self.stage == 'wrist camera':
            self.report(bowl, distance)

    def set_stage(self, stage, message):
        """Log when the arm starts following a different camera."""
        if stage != self.stage:
            self.stage, self.arrived = stage, False
            self.get_logger().info(message)

    def report(self, bowl, distance):
        if distance < 0.01 and not self.arrived:
            self.arrived = True
            self.get_logger().info(f'above the bowl, at {np.round(bowl[:2], 3)} in the base frame')
        elif distance > 0.03 and self.arrived:
            self.arrived = False
            self.get_logger().info('the bowl moved: following')
        if not self.arrived:
            self.get_logger().info(f'bowl at {np.round(bowl[:2], 3)}, tool {100 * distance:.1f} cm from its goal',
                                   throttle_duration_sec=1.0)

    def search_velocity(self, q):
        """Turn only the first joint, back and forth from -search_range to +search_range. At 0 the arm and
        the base camera face straight down the table (the base frame's x axis); the base camera turns with
        the joint, so it looks over the whole table."""
        if q[0] > self.p['search_range']:
            self.search_direction = -1.0
        elif q[0] < -self.p['search_range']:
            self.search_direction = 1.0
        q_dot = np.zeros_like(q)
        q_dot[0] = self.search_direction * self.p['search_speed']
        return q_dot

    def send(self, q, q_dot):
        """Turn joint velocities into a position command for the arm's trajectory controller, which takes
        positions: integrate them. Each frame the command moves by q_dot * dt from the last command, not
        from the measured joint angles q, which lag behind it (starting from them, the arm would move at a
        quarter of q_dot). It may lead q by at most max_lead, so it cannot run away if the arm is held back.
        The controller is to get there in lookahead seconds; the next frame's command arrives before that
        and replaces it. (Positions only: the controller rejects a trajectory that ends with a velocity.)"""
        p = self.p
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = min(now - self.last_send, 0.2)  # after a long gap (the simulation paused), do not jump
        self.last_send = now
        self.command_q = np.clip(self.command_q + q_dot * dt, q - p['max_lead'], q + p['max_lead'])
        self.command_q = np.clip(self.command_q, self.limits[:, 0], self.limits[:, 1])
        point = JointTrajectoryPoint(positions=self.command_q.tolist())
        point.time_from_start.nanosec = int(p['lookahead'] * 1e9)
        self.command.publish(JointTrajectory(joint_names=self.joints, points=[point]))

    # ---- the start pose

    def go_to_start_pose(self, now):
        """Find joint angles that put the tool at the look point, pointing down, by running the same
        controller on the kinematic model (no robot motion) until it gets there; then go there."""
        p = self.p
        look = np.array([p['look_distance'], 0.0, p['look_height']])
        q = self.joint_angles()
        dt = 0.05
        for _ in range(2000):
            q_by_name = dict(zip(self.joints, q))
            T_tool = self.tool.forward(q_by_name)
            v, w, error = tool_velocity(T_tool, look, 2.0, 0.5, 2.0)
            if np.linalg.norm(error) < 1e-3 and np.linalg.norm(np.cross(T_tool[:3, 2], DOWN)) < 1e-3:
                break
            q_dot = joint_velocities(self.tool.jacobian(q_by_name), T_tool, v, w, p['damping'])
            q = np.clip(q + q_dot * dt, self.limits[:, 0], self.limits[:, 1])
        else:
            self.get_logger().error(f'no joint angles found for the start pose {look}: change look_distance/look_height')
            self.phase = 'failed'
            return

        duration = max(3.0, np.abs(q - self.joint_angles()).max() / 0.4)  # at most 0.4 rad/s
        point = JointTrajectoryPoint(positions=q.tolist(), velocities=[0.0] * len(q))
        point.time_from_start.sec, point.time_from_start.nanosec = int(duration), int(duration % 1 * 1e9)
        self.command.publish(JointTrajectory(joint_names=self.joints, points=[point]))
        self.phase, self.phase_end = 'moving to start', now + duration + 0.5
        self.get_logger().info(f'moving to the start pose ({duration:.1f} s): tool {look} in the base frame, pointing down')


# ------------------------------------------------------------------ images

def rgb_of(msg):
    """The image as a height x width x 3 array (rows may be padded to msg.step bytes)."""
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    return rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)


def publish_debug_image(publisher, rgb, mask, pixel, header):
    """What the camera sees, with the detection on top (view it with rqt_image_view): the red pixels
    tinted green, a white cross on their centre."""
    image = rgb.copy()
    image[mask] = (0.5 * image[mask] + [0, 127, 0]).astype(np.uint8)
    if pixel is not None:
        u, v = int(pixel[0]), int(pixel[1])
        image[max(v - 1, 0):v + 2, max(u - 15, 0):u + 16] = (255, 255, 255)
        image[max(v - 15, 0):v + 16, max(u - 1, 0):u + 2] = (255, 255, 255)
    publisher.publish(Image(header=header, height=image.shape[0], width=image.shape[1], encoding='rgb8',
                            step=image.shape[1] * 3, data=image.tobytes()))


def main():
    rclpy.init()
    try:
        rclpy.spin(VisualServo())
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl-C: stop quietly
        pass


if __name__ == '__main__':
    main()
