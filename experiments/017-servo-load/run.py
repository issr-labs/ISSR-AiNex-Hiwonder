# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Experiment 017: what each leg servo has to give, as a guide for choosing servos for a robot of this size.

    python experiments/017-servo-load/run.py       # writes results.json, about 2 minutes

Torque and speed of all 12 leg joints, 500 times a second. The torque limit is 4 Nm in walking, the limit the walking policy was
trained with; 'share over 3.43 Nm' says how often the listed servo would not be enough.
"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
sys.path.insert(0, str(HERE.parent / '008-ball-kick'))
from issr_ainex.policy import LEGS, STANCE  # noqa: E402
from issr_ainex.robot import SimRobot  # noqa: E402
from run import kick, move  # noqa: E402  (the kick of experiment 008)

RATED = 3.43
JOINTS = [n[2:] for n in LEGS[:6]]


class Logged(SimRobot):
    log = None

    def step(self):
        real, d = self.substeps, self.data

        def many(model, data, n):
            for _ in range(n):
                step_one(model, data)
                if self.log is not None:
                    self.log.append(np.r_[d.actuator_force[self._leg_a], d.qvel[self._leg_v]])
        step_one, mujoco.mj_step = mujoco.mj_step, many
        try:
            super().step()
        finally:
            mujoco.mj_step = step_one
        assert real == self.substeps


def squat(robot):
    pose = dict(zip(LEGS, STANCE))
    low = dict(pose)
    for side, sign in (('l', 1), ('r', -1)):
        low[f'{side}_hip_pitch'], low[f'{side}_knee'], low[f'{side}_ank_pitch'] = -.85 * sign, 1.7 * sign, .85 * sign
    for _ in range(3):
        move(robot, low, 1.0)
        move(robot, pose, 1.0)


def walk(*command):
    return lambda robot: (robot.walk(*command), robot.advance(10))


TASKS = [('Stand', walk(0, 0, 0)), ('Squat, 1 s down, 1 s up', squat), ('Walk 0.15 m/s', walk(.15, 0, 0)), ('Walk 0.25 m/s', walk(.25, 0, 0)),
         ('Turn 0.5 rad/s', walk(0, 0, .5)), ('Kick', lambda robot: kick(robot, 'l'))]

if __name__ == '__main__':
    rows = []
    for name, task in TASKS:
        robot = Logged()
        robot.walk(0, 0, 0)
        robot.advance(1)
        robot.log = []
        task(robot)
        log = np.array(robot.log)
        for j, joint in enumerate(JOINTS):
            force, speed = np.abs(log[:, [j, j + 6]]), np.abs(log[:, [12 + j, 18 + j]])
            rows.append({'task': name, 'joint': joint, 'torque_rms_nm': round(float(np.sqrt((force ** 2).mean(0)).max()), 2),
                         'torque_95_percent_nm': round(float(np.quantile(force, .95)), 2), 'torque_peak_nm': round(float(force.max()), 2),
                         'share_over_3.43_nm': round(float((force > RATED).mean(0).max()), 3), 'speed_95_percent_rad_s': round(float(np.quantile(speed, .95)), 2),
                         'speed_peak_rad_s': round(float(speed.max()), 2), 'fell': bool(robot.fallen)})
        print(name, 'fell' if robot.fallen else 'up', [(r['joint'], r['torque_rms_nm'], r['torque_95_percent_nm'], r['speed_95_percent_rad_s']) for r in rows[-6:]], flush=True)
    (HERE / 'results.json').write_text(json.dumps(rows, indent=1) + '\n')
