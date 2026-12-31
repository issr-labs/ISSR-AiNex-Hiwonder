# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Pick and place trials.

    python experiments/010-pick-and-place/run.py [--trials 60] [--seed 2]

Random trials first, then 16 at the corners of the range and 8 with the block 10 mm outside it. Writes trials.csv row by row, then results.json.
"""
import argparse
import collections
import csv
import itertools
import json
import math
from pathlib import Path

import mujoco
import numpy as np
from task import AREA, new_robot, run_task, score, setup

HERE = Path(__file__).resolve().parent
YAW = math.radians(15)
parser = argparse.ArgumentParser()
parser.add_argument('--trials', type=int, default=60)
parser.add_argument('--seed', type=int, default=2)
args = parser.parse_args()

rng = np.random.default_rng(args.seed)
cases = [('random', rng.uniform(*AREA[0]), rng.uniform(*AREA[1]), rng.uniform(-YAW, YAW),
          str(rng.choice(['red', 'green', 'blue'])), rng.uniform(.015, .030), rng.uniform(.5, 1.0))
         for _ in range(args.trials)]
cases += [('edge', x, y, yaw, 'red', mass, .5)
          for x, y, yaw, mass in itertools.product(*AREA, (-YAW, YAW), (.015, .030))]
OUTSIDE = (.095, -.055), (.135, -.055), (.115, -.030), (.115, -.080)  # 10 mm beyond each side of the area
cases += [('outside', x, y, yaw, 'red', .020, .8) for (x, y), yaw in itertools.product(OUTSIDE, (-YAW, YAW))]

robot, rows = new_robot(), []
with open(HERE / 'trials.csv', 'w', newline='') as f:
    out = csv.writer(f)
    out.writerow(['kind', 'x', 'y', 'yaw_deg', 'colour', 'mass_g', 'friction', 'tries', 'robot_log', 'result',
                  'camera_error_mm', 'peak_arm_load'])
    for kind, x, y, yaw, colour, mass, friction in cases:
        hands = setup(robot, x, y, yaw, colour, mass, friction)
        seen = hands.find(robot.camera())
        true = robot.data.body('block_red').xpos - robot.position
        error = min((np.hypot(*(np.array(p[:2]) - true[:2])) * 1000 for p in seen.values()), default=float('nan'))
        arm = [a for n, a in robot.act.items() if '_sho_' in n or '_el_' in n]
        load = [0.0]

        def watch(r):
            load[0] = max(load[0], float(np.max(np.abs(r.data.actuator_force[arm]) / r.model.actuator_forcerange[arm, 1])))
        robot.on_step = watch
        log = run_task(hands)
        robot.on_step = None
        rows.append((kind, len(log), score(robot), error, load[0]))
        out.writerow([kind, f'{x:.4f}', f'{y:.4f}', f'{math.degrees(yaw):.1f}', colour, f'{mass * 1000:.0f}',
                      f'{friction:.2f}', len(log), '|'.join(log), rows[-1][2], f'{error:.1f}', f'{load[0]:.2f}'])
        f.flush()

result = {'mujoco': mujoco.__version__, 'seed': args.seed}
for kind in ('random', 'edge', 'outside'):
    part = [r for r in rows if r[0] == kind]
    done = [r for r in part if r[2] == 'on tray']
    result[kind] = {'trials': len(part), 'on_tray': len(done), 'on_tray_first_try': sum(r[1] == 1 for r in done),
                    'failures': dict(collections.Counter(r[2] for r in part if r[2] != 'on tray'))}
result['camera_error_mm'] = {'median': round(float(np.nanmedian([r[3] for r in rows])), 1),
                             'worst': round(float(np.nanmax([r[3] for r in rows])), 1)}
result['peak_arm_servo_load'] = round(max(r[4] for r in rows), 2)
(HERE / 'results.json').write_text(json.dumps(result, indent=1) + '\n')
print(json.dumps(result, indent=1))
