# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Experiment 016: slopes, slippery floors and uneven ground, with the walking of experiment 004.

    python experiments/016-rough-ground/run.py     # writes trials.csv and results.json, about 8 minutes with 3 processes
"""
import csv
import json
import math
import sys
from multiprocessing import Pool
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from issr_ainex import SCENE  # noqa: E402
from issr_ainex.robot import SimRobot  # noqa: E402

TRIALS, SECONDS, SPEED = 20, 8.0, 0.15
GROUNDS = [('flat', 0)]
GROUNDS += [(kind, v) for kind in ('uphill', 'downhill', 'across') for v in (4, 8, 12)]  # degrees
GROUNDS += [('slippery', v) for v in (.20, .10, .05)]  # friction coefficient
GROUNDS += [('uneven', v) for v in (3, 6, 9, 12)]  # mm, height difference of the tiles
TILE = .06  # m


def build(kind, value, rng, scene=SCENE, model_of=None):
    """The scene with this ground. model_of(spec) may dress it for a film."""
    spec = mujoco.MjSpec.from_file(str(scene))
    if kind == 'uneven':
        for i in range(-3, 28):
            for j in range(-6, 7):
                h = rng.uniform(0, value / 1000) if i > 1 else 0.0  # a flat start
                if h > .0005:
                    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=[i * TILE, j * TILE, h / 2 - .01], group=1,
                                            size=[TILE / 2, TILE / 2, h / 2 + .01], contype=1, conaffinity=0, friction=[1, .005, .0001],
                                            rgba=[.30 + 14 * h, .38 + 16 * h, .55 + 20 * h, 1])
    return spec.compile() if model_of is None else model_of(spec)


def prepare(robot, kind, value, rng):
    m, d = robot.model, robot.data
    robot.reset()
    grip = value if kind == 'slippery' else rng.uniform(.6, 1.0)
    for g in ('floor', 'l_foot', 'r_foot'):
        m.geom(g).friction[0] = grip
    if kind in ('uphill', 'downhill', 'across'):  # the same as tilting the floor: gravity leans, the floor stays level
        a = math.radians(value)
        lean = {'uphill': (-math.sin(a), 0), 'downhill': (math.sin(a), 0), 'across': (0, math.sin(a) * rng.choice([-1, 1]))}[kind]
        m.opt.gravity[:] = 9.81 * lean[0], 9.81 * lean[1], -9.81 * math.cos(a)
        true = m.opt.gravity / 9.81

        def imu():  # the sensor feels the leaning gravity
            r = d.body('body_link').xmat.reshape(3, 3)
            return d.qvel[3:6].copy(), r.T @ true
        robot.imu = imu
    d.qpos[robot._leg_q] += rng.uniform(-.05, .05, 12)
    robot.walk(SPEED, 0, 0, heading=0.0)


def trial(job):
    kind, value, number = job
    rng = np.random.default_rng(1000 + number)
    robot = SimRobot(model=build(kind, value, rng))
    prepare(robot, kind, value, rng)
    fell = ''
    for i in range(round(SECONDS * 100)):
        robot.step()
        if robot.fallen:
            fell = round((i + 1) / 100, 2)
            break
    return dict(ground=kind, value=value, trial=number, fell_after_s=fell, forward_m=round(robot.position[0], 3), aside_m=round(robot.position[1], 3))


if __name__ == '__main__':
    jobs = [(k, v, n) for k, v in GROUNDS for n in range(TRIALS)]
    with Pool(3) as pool, open(HERE / 'trials.csv', 'w', newline='') as f:
        rows = []
        out = csv.DictWriter(f, ['ground', 'value', 'trial', 'fell_after_s', 'forward_m', 'aside_m'])
        out.writeheader()
        for row in pool.imap(trial, jobs, chunksize=6):
            out.writerow(row)
            rows.append(row)
    table = []
    for k, v in GROUNDS:
        part = [r for r in rows if (r['ground'], r['value']) == (k, v)]
        up = [r['forward_m'] / SECONDS for r in part if r['fell_after_s'] == '']
        table.append({'ground': k, 'value': v, 'trials': len(part), 'falls': len(part) - len(up),
                      'speed_m_s': round(float(np.mean(up)), 3) if up else None})
        print(table[-1], flush=True)
    (HERE / 'results.json').write_text(json.dumps(table, indent=1) + '\n')
