#!/usr/bin/env python3
"""Make a demo video of the few-shot part recognition (part_scanner.py, few_shot.py) in simulation.

  ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py robot:=aubo_i10 tool:=torch
  ~/fsvenv/bin/python few_shot_demo.py --output few_shot_demo.mp4      (PyTorch: see README.md)

The robot learns three weld parts, then classifies them, each turned to a new angle, and a part it has not
learned. The video shows, side by side:
  a scene camera   a fixed camera added to the world for the demo (removed again at the end)
  the wrist camera what the robot sees, with the middle square the classifier uses marked
and over and under them: what the robot is doing, the pictures it has taken of the current part, the
library of learned parts, and the classifier's scores for each learned part against its threshold. A
subtitle over the scene camera explains each step, and cards at the start and end explain the idea and sum
up the results.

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
        self.explain = ''       # a subtitle explaining the current step, in plain words
        self.card = None        # (title, [paragraphs]): a card over the scene camera, at the start and end
        self.threshold = threshold
        self.nozzle = None      # where the torch's nozzle is in the wrist camera's picture: a box, or None


# ------------------------------------------------------------------ drawing a frame

def fonts(size, bold=False):
    return ImageFont.truetype(BOLD if bold else FONT, size)


def wrap(draw, text, font, width):
    """The text split into lines no wider than width pixels."""
    lines = []
    for paragraph in text.split('\n'):
        line = ''
        for word in paragraph.split():
            if line and draw.textlength(line + ' ' + word, font=font) > width:
                lines.append(line)
                line = word
            else:
                line = f'{line} {word}'.strip()
        lines.append(line)
    return lines


def draw_subtitle(draw, text, box):
    """The explanation of the current step, in a dark band at the bottom of box, like a film's subtitles."""
    font = fonts(22)
    lines = wrap(draw, text, font, box[2] - box[0] - 48)
    height = 18 + 30 * len(lines)
    top = box[3] - 40 - height
    draw.rounded_rectangle((box[0] + 12, top, box[2] - 12, top + height), radius=10, fill=(0, 0, 0, 185))
    for i, line in enumerate(lines):
        draw.text((box[0] + 24, top + 10 + 30 * i), line, font=font, fill=WHITE)


def draw_card(draw, card, box):
    """A title and paragraphs in a panel over the middle of box."""
    title, paragraphs = card
    left, right = box[0] + 60, box[2] - 60
    body = fonts(23)
    lines = []
    for paragraph in paragraphs:
        lines += wrap(draw, paragraph, body, right - left - 50) + ['']
    height = 90 + 32 * len(lines)
    top = (box[1] + box[3]) / 2 - height / 2
    draw.rounded_rectangle((left, top, right, top + height), radius=14, fill=(16, 18, 22, 225),
                           outline=AMBER, width=2)
    draw.text((left + 25, top + 22), title, font=fonts(32, True), fill=AMBER)
    for i, line in enumerate(lines):
        draw.text((left + 25, top + 80 + 32 * i), line, font=body, fill=WHITE)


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
    if status.card:
        draw_card(draw, status.card, SCENE_BOX)
    elif status.explain:
        draw_subtitle(draw, status.explain, SCENE_BOX)

    # Wrist camera, with the square the classifier uses
    if wrist is not None:
        scale = paste_fit(canvas, wrist, WRIST_BOX)
        cx, cy = (WRIST_BOX[0] + WRIST_BOX[2]) / 2, (WRIST_BOX[1] + WRIST_BOX[3]) / 2
        half = few_shot.CROP * scale / 2
        draw.rectangle((cx - half, cy - half, cx + half, cy + half), outline=AMBER, width=3)
        draw.text((cx - half + 6, cy - half + 4), 'classifier crop', font=fonts(16), fill=AMBER)
        if status.nozzle:                     # the torch's nozzle: point at it, it is greyed out for the classifier
            nx = WRIST_BOX[0] + status.nozzle[2] * scale + 8
            ny = WRIST_BOX[1] + (status.nozzle[1] + status.nozzle[3]) / 2 * scale
            draw.text((nx, ny), '← torch nozzle:\n   greyed out for\n   the classifier', font=fonts(15),
                      fill=WHITE, stroke_width=2, stroke_fill=(0, 0, 0))
    draw.text((WRIST_BOX[0] + 10, WRIST_BOX[3] - 28), 'wrist camera', font=fonts(16), fill=WHITE)

    # Under the wrist camera: the pictures of the current part, then the scores
    x0, y = WRIST_BOX[0], WRIST_BOX[3] + 14
    heading = f'Pictures of this part: {len(status.pictures)}'
    draw.text((x0, y), heading, font=fonts(20, True), fill=WHITE)
    draw.text((x0 + draw.textlength(heading, font=fonts(20, True)) + 12, y + 4), '(what the classifier sees)',
              font=fonts(15), fill=GREY)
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
    """A bar per learned part, as long as its score, on a scale from SCORE_AXIS[0] to SCORE_AXIS[1] drawn
    under them, with the threshold marked, and the verdict under the scale."""
    heading = 'Score: similarity to each learned part'
    draw.text((x0, y), heading, font=fonts(20, True), fill=WHITE)
    draw.text((x0 + draw.textlength(heading, font=fonts(20, True)) + 12, y + 4), '(1.0 = identical)',
              font=fonts(15), fill=GREY)
    bar_left, bar_right = x0 + 120, x0 + 500
    to_x = lambda score: bar_left + (bar_right - bar_left) * (score - SCORE_AXIS[0]) / (SCORE_AXIS[1] - SCORE_AXIS[0])
    threshold_x = to_x(status.threshold)
    draw.text((threshold_x, y + 36), f'threshold {status.threshold}', font=fonts(14), fill=RED, anchor='mb')
    y += 44
    for i, (name, score) in enumerate(status.ranking):
        row = y + i * 34
        colour = (GREEN if score >= status.threshold else AMBER) if i == 0 else GREY  # the best: accepted?
        draw.text((x0, row), name.replace('weld_part_', 'part '), font=fonts(18), fill=WHITE)
        draw.rectangle((bar_left, row + 2, bar_right, row + 22), fill=(50, 52, 58))
        draw.rectangle((bar_left, row + 2, max(bar_left, to_x(score)), row + 22), fill=colour)
        draw.text((bar_right + 10, row), f'{score:.3f}', font=fonts(18), fill=WHITE)
    bottom = y + len(status.ranking) * 34 - 6

    # The scale: a line under the bars with a tick and a label every 0.05 (the bars start at SCORE_AXIS[0],
    # not at 0, so that the small differences between scores show)
    draw.line((bar_left, bottom + 4, bar_right, bottom + 4), fill=GREY, width=1)
    for tick in np.arange(SCORE_AXIS[0], SCORE_AXIS[1] + 1e-9, 0.05):
        x = to_x(tick)
        draw.line((x, bottom + 4, x, bottom + 10), fill=GREY, width=1)
        draw.text((x, bottom + 12), f'{tick:.2f}', font=fonts(14), fill=GREY, anchor='ma')
    draw.line((threshold_x, y - 4, threshold_x, bottom + 4), fill=RED, width=2)
    draw.text((x0, bottom + 36), status.verdict[0], font=fonts(24, True), fill=status.verdict[1])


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
        if self.status.nozzle is None and self.tool_mask is not None:
            self.status.nozzle = self.tool_mask.getbbox()          # (left, top, right, bottom), or None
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
    status.card = ('Learning a part from a few pictures', [
        'The robot will learn three weld parts it has never seen, from a few pictures of each, and then '
        'recognise them, turned to new angles, and tell when a part is not one it has learned.',
        'Nothing is trained. A neural network trained beforehand on everyday photos (ResNet-50, ImageNet) '
        'turns each picture into 2048 numbers that describe how it looks: a feature vector. Learning a part '
        'means storing its feature vectors; recognising one means finding the stored pictures that look most '
        'like the new ones.'])
    scanner.hold(12)
    status.card = None
    for k, name in enumerate(LEARN):
        status.headline = f'Learning part {k + 1} of {len(LEARN)}: {name}'
        status.detail = 'Putting the part on the imaging spot'
        status.pictures, status.ranking, status.verdict = [], [], None
        status.explain = 'A new part is put on the imaging spot, the place in front of the robot where it looks at parts.'
        put_part(scanner, name, world, 0)
        status.detail = 'Photographing it: straight down, then from around it'
        status.explain = ('Step 1, photograph: the arm moves the wrist camera straight above the part, then around '
                          'it, looking down from 50 degrees. Only the orange square of each picture is used. '
                          'Viewpoints the arm cannot reach, or where the arm would be in the picture or the torch '
                          'would hit the arm, are skipped.')
        part_scanner.learn(scanner, library, embedder, name, spot)
        status.library[name] = status.pictures[0]
        status.detail = (f'Stored {len(library.parts[name])} feature vectors: {len(status.pictures)} pictures, '
                         f'and the straight-down one turned in 30 degree steps')
        status.explain = (f'Step 2, store: each of the {len(status.pictures)} pictures becomes a feature vector, '
                          f'kept under the name {name}. The straight-down picture is also stored turned in 30 '
                          f'degree steps: that is what the camera would see if the part were turned, so the part '
                          f'can be recognised however it lies. That is all the learning there is.')
        scanner.hold(8)
        remove_model(scanner, name)

    results = []
    for name, yaw in TEST:
        status.headline = 'Which part is this?'
        status.detail = f'A part on the spot, turned {yaw} degrees (the truth is hidden from the robot)'
        status.pictures, status.ranking, status.verdict = [], [], None
        status.explain = ('Now a part is put on the spot, turned to a new angle. The robot is not told which '
                          'part it is' + (', and this one is not one it has learned.' if name not in LEARN else '.'))
        put_part(scanner, name, world, yaw)
        status.detail = 'Photographing it, then comparing with the learned pictures'
        status.explain = ('Step 3, compare: the robot takes fewer pictures than when learning. Each becomes a '
                          'feature vector, which is compared with every stored one by cosine similarity: '
                          '1.0 means they look the same.')
        answer, ranking, _ = part_scanner.classify(scanner, library, embedder, spot, status.threshold)
        status.ranking = ranking
        truth = name if name in LEARN else 'not learned'
        right = answer == (name if name in LEARN else None)
        results.append(right)
        status.verdict = (f'{answer or "unknown part"}: {"right" if right else "wrong"}',
                          GREEN if right else RED)
        status.headline = f'It is {answer}' if answer else 'Unknown part: no score reaches the threshold'
        status.detail = f'Truth: {truth}'
        status.explain = ('Step 4, decide: a part\'s score is how close each new picture comes to that part\'s '
                          'stored pictures, averaged. The best-scoring part is the answer if its score passes '
                          f'the red threshold line ({status.threshold}); if no part reaches it, the part is '
                          'called unknown.')
        scanner.hold(9)
        remove_model(scanner, name)
    status.headline, status.detail = 'Done', f'{len(LEARN)} parts learned, {len(TEST)} parts classified'
    status.pictures, status.ranking, status.verdict, status.explain = [], [], None, ''
    unknown_right = [right for (name, _), right in zip(TEST, results) if name not in LEARN]
    status.card = ('Summary', [
        f'{len(LEARN)} parts learned, from a few pictures each, with no training.',
        f'{sum(results)} of {len(TEST)} parts identified correctly'
        + (f'; the part it had not learned was {"" if all(unknown_right) else "not "}reported as unknown.'
           if unknown_right else '.'),
        'Telling learned parts apart works well. Saying "unknown" is harder, because every weld part is grey '
        'metal plates on the same table: an unknown part can look a lot like a learned one.'])
    scanner.hold(10)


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
