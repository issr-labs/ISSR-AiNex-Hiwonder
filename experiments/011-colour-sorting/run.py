# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Colour sorting trials.

    python experiments/011-colour-sorting/run.py [--rounds 20] [--seed 2]

Each round is one red, one green and one blue block in random order, position and angle. Every block is one row
of trials.csv; results.json holds the counts.
"""
import argparse
import collections
import csv
import json
import math
from pathlib import Path

import mujoco
import numpy as np
from task import AREA, new_robot, serve, setup, sort_one, where

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser()
parser.add_argument('--rounds', type=int, default=20)
parser.add_argument('--seed', type=int, default=2)
args = parser.parse_args()

rng = np.random.default_rng(args.seed)
robot, rows, clean = new_robot(), [], 0
with open(HERE / 'trials.csv', 'w', newline='') as f:
    out = csv.writer(f)
    out.writerow(['round', 'colour', 'x', 'y', 'turn_deg', 'colour_seen', 'tries', 'ended'])
    for n in range(args.rounds):
        hands = setup(robot)
        order = [str(c) for c in rng.permutation(['red', 'green', 'blue'])]
        notes = {}
        for colour in order:
            x, y, turn = rng.uniform(*AREA[0]), rng.uniform(*AREA[1]), math.radians(rng.uniform(-15, 15))
            serve(robot, colour, x, y, turn)
            seen, tries, _ = sort_one(hands)
            notes[colour] = [n, colour, f'{x:.4f}', f'{y:.4f}', f'{math.degrees(turn):.1f}', seen, tries]
        ends = {c: 'robot fell' if robot.fallen else where(robot, c) for c in order}  # after all three
        for colour in order:
            rows.append((*notes[colour], ends[colour]))
            out.writerow(rows[-1])
        clean += all(ends[c] == f'{c} tray' for c in order)
        f.flush()

good = [r for r in rows if r[7] == f'{r[1]} tray']
result = {'mujoco': mujoco.__version__, 'seed': args.seed, 'blocks': len(rows), 'on_right_tray': len(good),
          'on_right_tray_first_try': sum(r[6] == 1 for r in good), 'colour_named_correctly': sum(r[5] == r[1] for r in rows),
          'rounds': args.rounds, 'rounds_with_all_three_right': clean,
          'by_colour': {c: sum(r[1] == c for r in good) for c in ('red', 'green', 'blue')},
          'failures': dict(collections.Counter(r[7] for r in rows if r not in good))}
(HERE / 'results.json').write_text(json.dumps(result, indent=1) + '\n')
print(json.dumps(result, indent=1))
