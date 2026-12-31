# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Carry to bin trials.

    python experiments/012-carry-to-bin/run.py [--trials 20] [--seed 2]

The block and the bin start somewhere new each time. Every trial is one row of trials.csv, written as it ends;
results.json holds the counts.
"""
import argparse
import collections
import csv
import json
import math
from pathlib import Path

import mujoco
import numpy as np
from task import AREA, new_robot, run_task, score, setup

HERE = Path(__file__).resolve().parent
CENTRE = np.array([-.2, 0])  # about where the robot stands after stepping back
parser = argparse.ArgumentParser()
parser.add_argument('--trials', type=int, default=20)
parser.add_argument('--seed', type=int, default=2)
args = parser.parse_args()

rng = np.random.default_rng(args.seed)
robot, rows = new_robot(), []
with open(HERE / 'trials.csv', 'w', newline='') as f:
    out = csv.writer(f)
    out.writerow(['trial', 'block_x', 'block_y', 'block_turn_deg', 'bin_side', 'bin_bearing_deg', 'bin_distance_m',
                  'bin_turn_deg', 'robot_log', 'result', 'sim_seconds'])
    for n in range(args.trials):
        x, y, turn = rng.uniform(*AREA[0]), rng.uniform(*AREA[1]), rng.uniform(-15, 15)
        side = 1 if n % 2 == 0 else -1
        bearing, far, bin_turn = side * rng.uniform(80, 150), rng.uniform(.45, .80), rng.uniform(-45, 45)
        place = CENTRE + far * np.array([math.cos(math.radians(bearing)), math.sin(math.radians(bearing))])
        hands = setup(robot, x, y, math.radians(turn), place, math.radians(bin_turn))
        log = run_task(hands, side)
        robot.advance(.5)
        rows.append((n, f'{x:.4f}', f'{y:.4f}', f'{turn:.1f}', 'left' if side > 0 else 'right', f'{bearing:.0f}',
                     f'{far:.2f}', f'{bin_turn:.0f}', log, score(robot), f'{robot.data.time:.1f}'))
        out.writerow(rows[-1])
        f.flush()

good = [r for r in rows if r[9] == 'in the bin']
result = {'mujoco': mujoco.__version__, 'seed': args.seed, 'trials': len(rows), 'in_the_bin': len(good),
          'failures': dict(collections.Counter(f'{r[8]}, {r[9]}' for r in rows if r not in good)),
          'median_seconds_when_good': float(np.median([float(r[10]) for r in good])) if good else None}
(HERE / 'results.json').write_text(json.dumps(result, indent=1) + '\n')
print(json.dumps(result, indent=1))
