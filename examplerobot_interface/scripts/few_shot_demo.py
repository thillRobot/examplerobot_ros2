#!/usr/bin/env python3
"""Make a demo video of the few-shot part recognition (part_scanner.py, few_shot.py) in simulation.

  ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py robot:=aubo_i10 tool:=torch
  ~/fsvenv/bin/python few_shot_demo.py --output few_shot_demo.mp4      (PyTorch: see README.md)

The robot learns three weld parts, then classifies them, each turned to a new angle, and a part it has not
learned. The video shows, side by side:
  a scene camera   a fixed camera added to the world for the demo (removed again at the end)
  the wrist camera what the robot sees, with the middle square the classifier uses marked
and over and under them: what the robot is doing, the pictures it has taken of the current part, the
library of learned parts, and the classifier's scores for each learned part against its threshold.

A frame is drawn each time a wrist camera image arrives (15 per second of simulated time), so the video
plays at the speed of the simulation; the moments the network is busy are skipped.
"""
import argparse
import shutil
import subprocess
import tempfile

import cv2
import numpy as np
import rclpy
from PIL import Image as PILImage
from PIL import ImageDraw, ImageFont
from sensor_msgs.msg import Image

import few_shot
import part_scanner
from few_shot_eval import clear_table, spot_in_world

LEARN = ['weld_part_057', 'weld_part_074', 'weld_part_088']   # 2 plates, a pipe on a plate, 3 plates
TEST = [('weld_part_074', 70), ('weld_part_018', 30),         # (part, how far it is turned [deg]);
        ('weld_part_088', -120), ('weld_part_057', 160)]       # weld_part_018 was not learned

FPS = 15
SIZE = (1600, 900)                     # video frame, width x height [pixels]
SCENE_BOX = (20, 76, 980, 796)         # where each view goes in the frame: left, top, right, bottom
WRIST_BOX = (1000, 76, 1580, 511)
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
BOLD = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
GREEN, RED, AMBER, GREY, WHITE = (60, 200, 90), (230, 70, 60), (240, 180, 40), (150, 150, 150), (235, 235, 235)
SCORE_AXIS = (0.75, 1.0)               # the score bars span this range, so small differences show

# The scene camera: in the world, front left of the table, looking at the imaging spot and the robot. Its
# pose (x y z roll pitch yaw) goes to ros_gz_sim create, which ignores a pose in the model itself.
SCENE_CAMERA_POSE = (-0.25, 1.05, 2.65, 0.0, 0.43, -0.76)
SCENE_CAMERA = '''<sdf version="1.9"><model name="demo_camera"><static>true</static>
  <link name="link"><sensor name="camera" type="camera">
    <topic>demo_camera/image</topic><update_rate>15</update_rate><always_on>true</always_on>
    <camera><horizontal_fov>0.9</horizontal_fov><image><width>960</width><height>720</height></image>
      <clip><near>0.05</near><far>30</far></clip></camera>
  </sensor></link></model></sdf>'''


class Status:
    """What the video shows besides the cameras; the demo below updates it as it goes."""

    def __init__(self, threshold):
        self.headline = ''      # what the robot is doing, large
        self.detail = ''        # and a line more about it
        self.pictures = []      # the crops of the pictures taken of the current part
        self.library = {}       # learned part name -> a thumbnail (its straight-down crop)
        self.ranking = []       # [(part, score)] for the current part, once classified
        self.verdict = None     # (text, colour) once classified
        self.threshold = threshold


# ------------------------------------------------------------------ drawing a frame

def fonts(size, bold=False):
    return ImageFont.truetype(BOLD if bold else FONT, size)


def paste_fit(canvas, image, box):
    """Paste image scaled into box (left, top, right, bottom); return the scale."""
    w, h = box[2] - box[0], box[3] - box[1]
    canvas.paste(image.resize((w, h), PILImage.BILINEAR), box[:2])
    return w / image.width


def draw_frame(status, scene, wrist):
    """One video frame (a numpy BGR image for OpenCV) from the status and the latest camera images."""
    canvas = PILImage.new('RGB', SIZE, (24, 26, 30))
    draw = ImageDraw.Draw(canvas, 'RGBA')

    # Title bar
    draw.text((20, 18), 'Few-shot part recognition with the wrist camera', font=fonts(30, True), fill=WHITE)
    draw.text((SIZE[0] - 20, 26), 'ResNet-50 features  |  cosine similarity  |  nearest stored picture',
              font=fonts(18), fill=GREY, anchor='ra')

    # Scene camera, with what the robot is doing over its top
    if scene is not None:
        paste_fit(canvas, scene, SCENE_BOX)
    left, top = SCENE_BOX[:2]
    draw.rectangle((left, top, SCENE_BOX[2], top + 84), fill=(0, 0, 0, 150))
    draw.text((left + 16, top + 10), status.headline, font=fonts(30, True), fill=WHITE)
    draw.text((left + 16, top + 50), status.detail, font=fonts(20), fill=(210, 210, 210))
    draw.text((left + 10, SCENE_BOX[3] - 28), 'scene camera', font=fonts(16), fill=WHITE)

    # Wrist camera, with the square the classifier uses
    if wrist is not None:
        scale = paste_fit(canvas, wrist, WRIST_BOX)
        cx, cy = (WRIST_BOX[0] + WRIST_BOX[2]) / 2, (WRIST_BOX[1] + WRIST_BOX[3]) / 2
        half = few_shot.CROP * scale / 2
        draw.rectangle((cx - half, cy - half, cx + half, cy + half), outline=AMBER, width=3)
        draw.text((cx - half + 6, cy - half + 4), 'classifier crop', font=fonts(16), fill=AMBER)
    draw.text((WRIST_BOX[0] + 10, WRIST_BOX[3] - 28), 'wrist camera', font=fonts(16), fill=WHITE)

    # Under the wrist camera: the pictures of the current part, then the scores
    x0, y = WRIST_BOX[0], WRIST_BOX[3] + 14
    draw.text((x0, y), f'Pictures of this part: {len(status.pictures)}', font=fonts(20, True), fill=WHITE)
    for i, picture in enumerate(status.pictures[-8:]):          # the latest 8, in a row
        canvas.paste(picture.resize((68, 68)), (x0 + i * 72, y + 32))
    y += 116
    if status.ranking:
        draw_scores(draw, status, x0, y)

    # Under the scene camera: the learned parts
    y = SCENE_BOX[3] + 10
    draw.text((20, y + 30), 'Learned\nparts', font=fonts(20, True), fill=WHITE)
    for i, (name, thumbnail) in enumerate(status.library.items()):
        x = 130 + i * 190
        canvas.paste(thumbnail.resize((76, 76)), (x, y))
        draw.text((x + 84, y + 26), name.replace('weld_part_', 'part '), font=fonts(18), fill=WHITE)
    return cv2.cvtColor(np.asarray(canvas), cv2.COLOR_RGB2BGR)


def draw_scores(draw, status, x0, y):
    """A bar per learned part, as long as its score (from SCORE_AXIS[0]), with the threshold marked, and the
    verdict under them."""
    draw.text((x0, y), 'Score: similarity to each learned part', font=fonts(20, True), fill=WHITE)
    bar_left, bar_right = x0 + 120, x0 + 500
    to_x = lambda score: bar_left + (bar_right - bar_left) * (score - SCORE_AXIS[0]) / (SCORE_AXIS[1] - SCORE_AXIS[0])
    y += 34
    for i, (name, score) in enumerate(status.ranking):
        row = y + i * 34
        colour = (GREEN if score >= status.threshold else AMBER) if i == 0 else GREY  # the best: accepted?
        draw.text((x0, row), name.replace('weld_part_', 'part '), font=fonts(18), fill=WHITE)
        draw.rectangle((bar_left, row + 2, bar_right, row + 22), fill=(50, 52, 58))
        draw.rectangle((bar_left, row + 2, max(bar_left, to_x(score)), row + 22), fill=colour)
        draw.text((bar_right + 10, row), f'{score:.3f}', font=fonts(18), fill=WHITE)
    threshold_x = to_x(status.threshold)
    bottom = y + len(status.ranking) * 34
    draw.line((threshold_x, y - 6, threshold_x, bottom), fill=RED, width=2)
    draw.text((threshold_x, bottom), f'threshold {status.threshold}', font=fonts(14), fill=RED, anchor='ma')
    draw.text((x0, bottom + 24), status.verdict[0], font=fonts(24, True), fill=status.verdict[1])


# ------------------------------------------------------------------ the recording scanner

class RecordingScanner(part_scanner.PartScanner):
    """A PartScanner that also draws and records a video frame for every wrist camera image, and keeps the
    crops of the pictures it takes for the video."""

    def __init__(self, status, writer):
        super().__init__()
        self.status, self.writer, self.scene = status, writer, None
        self.recording = False  # set when the demo starts
        self.create_subscription(Image, '/demo_camera/image', self.on_scene, 1)

    def on_scene(self, msg):
        rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        self.scene = PILImage.fromarray(rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3).copy())

    def on_image(self, msg):
        super().on_image(msg)
        if self.recording:
            self.writer.write(draw_frame(self.status, self.scene, self.image))

    def move_to(self, q_goal):
        image = super().move_to(q_goal)
        if image is not None:
            self.status.pictures.append(few_shot.crop(image))
        return image

    def hold(self, seconds):
        """Keep recording, with nothing changing, for seconds (simulated)."""
        end = self.get_clock().now().nanoseconds * 1e-9 + seconds
        self.wait_until(lambda: self.get_clock().now().nanoseconds * 1e-9 > end, seconds + 5)

    def run(self, command):
        """Run a command (such as spawning a part) while recording, so the video does not stop."""
        process = subprocess.Popen(command, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.wait_until(lambda: process.poll() is not None, 60)


# ------------------------------------------------------------------ the demo

def put_part(scanner, name, world_xy, yaw_deg):
    scanner.run(['ros2', 'run', 'examplerobot_gazebo', 'spawn_weld_parts.py', name,
                 '--x', str(world_xy[0]), '--y', str(world_xy[1]), '--yaw', str(np.radians(yaw_deg))])


def remove_model(scanner, name):
    scanner.run(['gz', 'service', '-s', '/world/exampleworld/remove', '--reqtype', 'gz.msgs.Entity',
                 '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', f'name: "{name}" type: MODEL'])


def demo(scanner, status, library, embedder):
    spot = np.array([0.6, 0.0, 0.0])
    world = spot_in_world(spot)

    status.headline, status.detail = 'Few-shot learning', 'Learn each part from a few pictures; no training'
    scanner.hold(3)
    for k, name in enumerate(LEARN):
        status.headline = f'Learning part {k + 1} of {len(LEARN)}: {name}'
        status.detail = 'Putting the part on the imaging spot'
        status.pictures, status.ranking, status.verdict = [], [], None
        put_part(scanner, name, world, 0)
        status.detail = 'Photographing it: straight down, then from around it'
        part_scanner.learn(scanner, library, embedder, name, spot)
        status.library[name] = status.pictures[0]
        status.detail = (f'Stored {len(library.parts[name])} feature vectors: {len(status.pictures)} pictures, '
                         f'and the straight-down one turned in 30 degree steps')
        scanner.hold(3)
        remove_model(scanner, name)

    for name, yaw in TEST:
        status.headline = 'Which part is this?'
        status.detail = f'A part on the spot, turned {yaw} degrees (the truth is hidden from the robot)'
        status.pictures, status.ranking, status.verdict = [], [], None
        put_part(scanner, name, world, yaw)
        status.detail = 'Photographing it, then comparing with the learned pictures'
        answer, ranking, _ = part_scanner.classify(scanner, library, embedder, spot, status.threshold)
        status.ranking = ranking
        truth = name if name in LEARN else 'not learned'
        right = answer == (name if name in LEARN else None)
        status.verdict = (f'{answer or "unknown part"}: {"right" if right else "wrong"}',
                          GREEN if right else RED)
        status.headline = f'It is {answer}' if answer else 'Unknown part: no score reaches the threshold'
        status.detail = f'Truth: {truth}'
        scanner.hold(5)
        remove_model(scanner, name)
    status.headline, status.detail = 'Done', f'{len(LEARN)} parts learned, {len(TEST)} parts classified'
    status.pictures, status.ranking, status.verdict = [], [], None
    scanner.hold(3)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--output', default='few_shot_demo.mp4')
    parser.add_argument('--threshold', type=float, default=few_shot.DEFAULT_THRESHOLD)
    args = parser.parse_args()

    clear_table()
    library_folder = tempfile.mkdtemp(prefix='few_shot_demo_')   # a fresh library, not ~/.ros/part_library
    library = few_shot.PartLibrary(library_folder, few_shot.Embedder.name)
    embedder = few_shot.Embedder()
    status = Status(args.threshold)
    writer = cv2.VideoWriter(args.output, cv2.VideoWriter_fourcc(*'avc1'), FPS, SIZE)  # H.264
    rclpy.init()
    scanner = RecordingScanner(status, writer)

    # The scene camera, and a bridge that brings its images into ROS
    pose = [str(v) for v in SCENE_CAMERA_POSE]
    scanner.run(['ros2', 'run', 'ros_gz_sim', 'create', '-string', SCENE_CAMERA, '-x', pose[0], '-y', pose[1],
                 '-z', pose[2], '-R', pose[3], '-P', pose[4], '-Y', pose[5]])
    bridge = subprocess.Popen(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                               '/demo_camera/image@sensor_msgs/msg/Image[gz.msgs.Image'],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        scanner.wait_for_robot()
        scanner.wait_until(lambda: scanner.scene is not None, 30)
        scanner.recording = True
        demo(scanner, status, library, embedder)
    finally:
        writer.release()
        bridge.terminate()
        remove_model(scanner, 'demo_camera')
        scanner.destroy_node()
        rclpy.shutdown()
        shutil.rmtree(library_folder)
    print('wrote', args.output)


if __name__ == '__main__':
    main()
