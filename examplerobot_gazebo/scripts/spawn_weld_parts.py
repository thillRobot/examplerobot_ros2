#!/usr/bin/env python3
"""Put welded steel and aluminum parts from the weld part library (models/weld_part_NNN, made by
tools/make_weld_parts.py) on the table in the running Gazebo simulation.

  ros2 run examplerobot_gazebo spawn_weld_parts.py --random 5                  # 5 random parts, in free spots
  ros2 run examplerobot_gazebo spawn_weld_parts.py --random 3 --type pipe      # ... only pipes on plates
  ros2 run examplerobot_gazebo spawn_weld_parts.py weld_part_007 --x 0.7 --y 0.2 --yaw 0.5
  ros2 run examplerobot_gazebo spawn_weld_parts.py --list                      # what is in the library

The list (models/weld_parts.csv) has each part's type, finish (steel or aluminum, roughness, metalness),
size and mass. Positions are in the world frame: the table top spans x 0.28 to 1.5, y -0.61 to 0.61, and the
robot stands at x = 1.30, so random parts go in front of it.
"""
import argparse
import csv
import os
import subprocess

import numpy as np
from ament_index_python.packages import get_package_share_directory

TABLE_TOP_Z = 1.767
FREE_X, FREE_Y = (0.36, 1.08), (-0.53, 0.53)   # where random parts may go (their centres) [m]


def library():
    models = os.path.join(get_package_share_directory('examplerobot_gazebo'), 'models')
    with open(os.path.join(models, 'weld_parts.csv')) as fh:
        return models, {row['name']: row for row in csv.DictReader(fh)}


def spawn(models, name, x, y, yaw):
    subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-file', os.path.join(models, name, 'model.sdf'),
                    '-name', name, '-allow_renaming', 'true', '-x', '%.3f' % x, '-y', '%.3f' % y,
                    '-z', '%.3f' % (TABLE_TOP_Z + 0.005), '-Y', '%.3f' % yaw], check=True, capture_output=True)


def free_spots(parts, rng, tries=500):
    """A spot for each part where it overlaps no other: each part is a circle around its footprint."""
    placed = []
    for row in parts:
        radius = np.hypot(float(row['x_m']), float(row['y_m'])) / 2
        for _ in range(tries):
            x, y = rng.uniform(*FREE_X), rng.uniform(*FREE_Y)
            if all(np.hypot(x - px, y - py) > radius + pr + 0.02 for px, py, pr in placed):
                placed.append((x, y, radius))
                yield row['name'], x, y, rng.uniform(-np.pi, np.pi)
                break
        else:
            print('no room left on the table for %s' % row['name'])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('names', nargs='*', help='parts to spawn, e.g. weld_part_007')
    parser.add_argument('--random', type=int, default=0, help='spawn this many random parts in free spots')
    parser.add_argument('--type', choices=['1 plate', '2 plates', '3 plates', 'pipe'], help='with --random: only this type')
    parser.add_argument('--metal', choices=['steel', 'aluminum'], help='with --random: only this metal')
    parser.add_argument('--seed', type=int)
    parser.add_argument('--x', type=float, default=0.85)
    parser.add_argument('--y', type=float, default=0.0)
    parser.add_argument('--yaw', type=float, default=0.0)
    parser.add_argument('--list', action='store_true', help='list the library and exit')
    args = parser.parse_args()

    models, parts = library()
    if args.list:
        for row in parts.values():
            print('%s  %-16s %-22s %.2f x %.2f x %.2f m  %.2f kg' % (
                row['name'], row['type'], row['finish'], float(row['x_m']), float(row['y_m']), float(row['z_m']),
                float(row['mass_kg'])))
        return
    for name in args.names:
        spawn(models, name, args.x, args.y, args.yaw)
        print('spawned %s at (%.2f, %.2f)' % (name, args.x, args.y))
    if args.random:
        rng = np.random.default_rng(args.seed)
        pool = [row for row in parts.values() if (not args.type or row['type'].startswith(args.type))
                and (not args.metal or row['metal'] == args.metal)]
        chosen = [pool[i] for i in rng.choice(len(pool), min(args.random, len(pool)), replace=False)]
        for name, x, y, yaw in free_spots(chosen, rng):
            spawn(models, name, x, y, yaw)
            print('spawned %s (%s, %s) at (%.2f, %.2f)' % (name, parts[name]['type'], parts[name]['finish'], x, y))


if __name__ == '__main__':
    main()
