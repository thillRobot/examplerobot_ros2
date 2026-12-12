#!/usr/bin/env python3
"""Test the few-shot part recognition (part_scanner.py) in simulation, with parts from the weld part library.

  ros2 launch examplerobot_gazebo examplerobot_gazebo.launch.py robot:=aubo_i10
  ros2 run examplerobot_interface few_shot_eval.py --learn 10 --unknown 5

  1. learn: put each of --learn parts on the imaging spot (lying straight) and learn it
  2. test:  put each learned part back, turned to a random angle and a little off the middle of the spot, and
            classify it; then the same with --unknown parts that were not learned (they should come out as
            unknown)
It prints each result, the accuracy, and the scores of the right answers and of the unknown parts, to help
choose the threshold. The parts are learned into a fresh library (--library), not ~/.ros/part_library.
"""
import argparse
import csv
import os
import re
import shutil
import subprocess

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory

import few_shot
import part_scanner

ROBOT_BASE = np.array([1.30, 0.0])  # where the launch file puts the robot (x, y), facing -x


def spot_in_world(spot):
    """The robot faces -x, so the spot at (x, y) in its base frame is at (1.30 - x, -y) in the world."""
    return ROBOT_BASE - spot[:2]


def put_part(name, xy, yaw):
    subprocess.run(['ros2', 'run', 'examplerobot_gazebo', 'spawn_weld_parts.py', name,
                    '--x', str(xy[0]), '--y', str(xy[1]), '--yaw', str(yaw)], check=True, capture_output=True)


def remove_part(name):
    subprocess.run(['gz', 'service', '-s', '/world/exampleworld/remove', '--reqtype', 'gz.msgs.Entity',
                    '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', f'name: "{name}" type: MODEL'],
                   check=True, capture_output=True)


def clear_table():
    """Remove every weld part in the simulation, so only the part under test is on the spot."""
    models = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True).stdout
    for name in sorted(set(re.findall(r'weld_part_\d+', models))):
        remove_part(name)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--learn', type=int, default=10, help='how many parts to learn')
    parser.add_argument('--unknown', type=int, default=5, help='how many parts that were not learned to test')
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--library', default='/tmp/few_shot_eval_library')
    parser.add_argument('--threshold', type=float, default=few_shot.DEFAULT_THRESHOLD)
    parser.add_argument('--save-images', metavar='FOLDER', help='keep every camera image here (to try changes offline)')
    args = parser.parse_args()

    # The parts: a random choice from the weld part library, each type in proportion
    catalog = os.path.join(get_package_share_directory('examplerobot_gazebo'), 'models', 'weld_parts.csv')
    names = [row['name'] for row in csv.DictReader(open(catalog))]
    rng = np.random.default_rng(args.seed)
    chosen = rng.choice(names, args.learn + args.unknown, replace=False)
    to_learn, unknown = list(chosen[:args.learn]), list(chosen[args.learn:])

    clear_table()
    shutil.rmtree(args.library, ignore_errors=True)
    library = few_shot.PartLibrary(args.library, few_shot.Embedder.name)
    embedder = few_shot.Embedder()
    rclpy.init()
    scanner = part_scanner.PartScanner()
    spot = np.array([0.6, 0.0, 0.0])
    world = spot_in_world(spot)

    def save(images, prefix):
        if args.save_images:
            os.makedirs(args.save_images, exist_ok=True)
            for i, image in enumerate(images):
                image.save(os.path.join(args.save_images, f'{prefix}_{i}.png'))

    if args.save_images:   # the empty spot, from the viewpoints used for learning
        save(scanner.photograph(spot, part_scanner.LEARN_RING)[0], 'empty')

    print(f'learning {len(to_learn)} parts')
    for name in to_learn:
        put_part(name, world, 0.0)
        save(part_scanner.learn(scanner, library, embedder, name, spot), f'learn_{name}')
        remove_part(name)

    print('testing: each part turned to a random angle and up to 3 cm off the middle of the spot')
    right, right_scores, unknown_scores = 0, [], []
    for name in to_learn + unknown:
        yaw = rng.uniform(-np.pi, np.pi)
        offset = rng.uniform(-0.03, 0.03, 2)
        put_part(name, world + offset, yaw)
        answer, ranking, images = part_scanner.classify(scanner, library, embedder, spot, args.threshold)
        save(images, f'test_{name}')
        remove_part(name)
        expected = name if name in to_learn else None
        right += answer == expected
        best_score = ranking[0][1]
        if expected:
            right_scores.append(dict(ranking)[name])
        else:
            unknown_scores.append(best_score)
        print(f'RESULT {name}: turned {np.degrees(yaw):4.0f} deg -> {answer or "unknown"} '
              f'({"right" if answer == expected else "WRONG, expected " + (expected or "unknown")}); '
              f'best {ranking[0][0]} {best_score:.3f}, second {ranking[1][0]} {ranking[1][1]:.3f}')

    total = len(to_learn) + len(unknown)
    print(f'\n{right} of {total} right ({100 * right / total:.0f}%)')
    print('score of the right part, learned parts:', ' '.join(f'{s:.3f}' for s in sorted(right_scores)))
    print('best score, unknown parts:             ', ' '.join(f'{s:.3f}' for s in sorted(unknown_scores)))
    scanner.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
