# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Experiment 015: one leg servo stops working while the robot walks. Does it fall?

    python experiments/015-dead-motor/run.py      # writes trials.csv and results.json, about 8 minutes with 3 processes

Limp: the servo gives no torque. Stuck: the joint no longer moves. The robot either walks on as if nothing had happened, or
is told to stand 0.1 s after the failure.
"""
import csv
import json
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from issr_ainex.policy import LEGS  # noqa: E402
from issr_ainex.robot import SimRobot  # noqa: E402

TRIALS = 10  # each side, so 20 for each kind of joint
WATCH = 5.0  # s after the failure
JOINTS = [n[2:] for n in LEGS[:6]]


def fail(robot, joint, how):
    a, v = robot.act[joint], robot.vadr[joint]
    robot.model.actuator_gainprm[a, 0], robot.model.actuator_biasprm[a, :3] = 0, 0
    if how == 'stuck':
        robot.model.dof_frictionloss[v] = 60.0  # Nm, more than anything in the robot can move
        robot.model.dof_solref[v] = .004, 1


def start(seed, model_robot=None):
    """Walking robot just before the failure, with random start, floor and moment."""
    rng = np.random.default_rng(seed)
    robot = model_robot or SimRobot()
    robot.reset()
    for g in ('floor', 'l_foot', 'r_foot'):
        robot.model.geom(g).friction[0] = rng.uniform(.6, 1.2)
    robot.data.qpos[robot._leg_q] += rng.uniform(-.05, .05, 12)
    robot.walk(.15, 0, 0, heading=0.0)
    robot.advance(3 + rng.uniform(0, 1))
    return robot


def trial(job):
    joint, how, then, number = job
    robot = start(number)
    x = robot.position[0]
    if joint:
        fail(robot, joint, how)
    fell = ''
    for i in range(round(WATCH * 100)):
        if i == 10 and then == 'stop':
            robot.stop()
        robot.step()
        if robot.fallen:
            fell = round((i + 1) / 100, 2)
            break
    return dict(joint=joint or 'none', failure=how, then=then, trial=number, fell_after_s=fell, moved_m=round(robot.position[0] - x, 3))


JOBS = [('', 'none', then, n) for then in ('walk on', 'stop') for n in range(20)]
JOBS += [(f'{side}_{j}', how, then, n) for j in JOINTS for how in ('limp', 'stuck') for then in ('walk on', 'stop')
         for side in 'lr' for n in range(TRIALS)]

if __name__ == '__main__':
    with Pool(3) as pool, open(HERE / 'trials.csv', 'w', newline='') as f:
        rows = []
        out = csv.DictWriter(f, ['joint', 'failure', 'then', 'trial', 'fell_after_s', 'moved_m'])
        out.writeheader()
        for row in pool.imap(trial, JOBS, chunksize=6):
            out.writerow(row)
            rows.append(row)
    table = []
    for j in ['none'] + JOINTS:
        for how in (('none',) if j == 'none' else ('limp', 'stuck')):
            for then in ('walk on', 'stop'):
                part = [r for r in rows if r['joint'].endswith(j) and r['failure'] == how and r['then'] == then]
                falls = [r['fell_after_s'] for r in part if r['fell_after_s'] != '']
                table.append({'joint': j, 'failure': how, 'then': then, 'trials': len(part), 'falls': len(falls),
                              'fell_after_s_median': round(float(np.median(falls)), 2) if falls else None})
                print(table[-1], flush=True)
    (HERE / 'results.json').write_text(json.dumps(table, indent=1) + '\n')
