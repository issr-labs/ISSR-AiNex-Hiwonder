# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""How much does each difference between simulation and robot change walking?

    python experiments/003-sim-to-robot/run.py              # all settings; finished rows are kept
    python experiments/003-sim-to-robot/run.py --only armature
    python experiments/003-sim-to-robot/run.py --fresh      # start again

Each setting walks 7 commands from 2 starts: 14 runs of 10 s, the AiNexGym policy on the ISSR model.
"""
import argparse
import json
import math
import os
import sys
from collections import deque
from pathlib import Path

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from issr_ainex.policy import KD, KP, TORQUE  # noqa: E402
from issr_ainex.robot import RATE, SimRobot  # noqa: E402
from issr_ainex.servos import TICKS_PER_RADIAN  # noqa: E402

COMMANDS = {'stand': (0, 0, 0), 'forward': (.15, 0, 0), 'fast': (.25, 0, 0), 'back': (-.1, 0, 0),
            'left': (0, .05, 0), 'turn': (0, 0, .5), 'forward and turn': (.15, 0, .4)}
SEEDS, SECONDS = (1, 2), 10
ROBOT = {'ticks': True, 'hz': 50, 'torque': 3.43}  # known differences of the real AiNex

SETTINGS = {'reference': [('simulation as trained', {})]}
SETTINGS['servo'] = [('positions rounded to 0.24 deg', {'ticks': True}), ('commands at 50 Hz', {'hz': 50})]
SETTINGS['delay'] = [(f'{ms} ms', {'delay': ms}) for ms in (10, 20, 40)]
SETTINGS['feedback'] = [('joint readings at 50 Hz, 20 ms old', {'readings': 'slow'}),
                        ('one leg every 20 ms, in turn', {'readings': 'legs'}),
                        ('none: servo model in their place', {'readings': 'model'}),
                        ('none: last command in their place', {'readings': 'command'})]
SETTINGS['armature'] = [(f'{a:g} kg m2', {'armature': a}) for a in (.004, .01, .02, .05, .15)]
SETTINGS['torque'] = [(f'{t:g} N m', {'torque': t}) for t in (3.43, 2.5, 2.0, 1.5)]
SETTINGS['strength'] = [('gains and torque at 70%', {'strength': .7})]
SETTINGS['friction'] = [(f'{f:g}', {'friction': f}) for f in (.3, .5, 1.2)]
SETTINGS['imu'] = [('noise 0.2 rad/s and 0.05 g', {'imu': 1}), ('noise twice as large', {'imu': 2}),
                   ('mounted 3 deg off', {'imu_lean': 3})]
SETTINGS['mass'] = [('2.45 kg', {'mass': 2.45})]
SETTINGS['together'] = [
    ('A: rounding, 50 Hz, 3.43 N m', ROBOT),
    ('B: A, 10 ms delay, readings 20 ms old, IMU noise, 2.45 kg',
     {**ROBOT, 'delay': 10, 'readings': 'slow', 'imu': 1, 'mass': 2.45}),
    ('B with servo inertia 0.02',
     {**ROBOT, 'delay': 10, 'readings': 'slow', 'imu': 1, 'mass': 2.45, 'armature': .02}),
    ('C: B, but one leg read every 20 ms', {**ROBOT, 'delay': 10, 'readings': 'legs', 'imu': 1, 'mass': 2.45}),
    ('C with servo inertia 0.02',
     {**ROBOT, 'delay': 10, 'readings': 'legs', 'imu': 1, 'mass': 2.45, 'armature': .02})]


class GapRobot(SimRobot):
    """SimRobot with the differences of one setting between the policy and the servos."""

    def __init__(self, seed=0, ticks=False, hz=100, torque=4.0, delay=0, readings='exact', armature=.1, strength=1.0,
                 friction=1.0, imu=0, imu_lean=0, mass=None):
        super().__init__()
        m = self.model
        self.rng = np.random.default_rng(seed)
        self.ticks, self.every, self.readings, self.noise = ticks, RATE // hz, readings, imu
        self.lean = math.radians(imu_lean)
        m.actuator_forcerange[self._leg_a] = -torque * strength, torque * strength
        m.actuator_gainprm[self._leg_a, 0] *= strength
        m.actuator_biasprm[self._leg_a, 1:3] *= strength
        m.dof_armature[self._leg_v] = armature
        m.geom('floor').friction[0] = friction
        for side in 'lr':
            m.geom(f'{side}_foot').friction[0] = friction
        if mass:
            m.body('body_link').mass[0] += mass - m.body_mass.sum()
        self.queue = deque(maxlen=delay * RATE // 1000 + 1)
        self.old = deque(maxlen=3)
        self.n = 0

        act = self.policy.act

        def through(command, gyro, gravity, q, dq):
            if self.readings == 'command' and self.queue:
                q, dq = self.sent, (self.sent - self.before) * RATE
            elif self.readings == 'slow':
                if self.n % 2 == 0:
                    self.old.append(q.copy())
                q = self.old[0]
                dq = (self.old[1] - self.old[0]) * RATE / 2 if len(self.old) > 1 else dq * 0
            elif self.readings == 'legs':  # what the 115200 baud servo bus can carry beside 12 commands
                if self.n % 2 == 0:
                    if self.n == 0:
                        self.seen, self.rate = q.copy(), np.zeros(12)
                    self.seen, self.rate = self.seen.copy(), self.rate.copy()
                    leg = slice(0, 6) if self.n % 4 == 0 else slice(6, 12)
                    self.rate[leg] = (q[leg] - self.seen[leg]) * RATE / 4
                    self.seen[leg] = q[leg]
                q, dq = self.seen, self.rate
            elif self.readings == 'model':  # a servo without load follows the command
                if self.n == 0:
                    self.guess, self.speed = q.copy(), np.zeros(12)
                else:
                    for _ in range(10):
                        push = np.clip(KP * (self.sent - self.guess) - KD * self.speed, -TORQUE, TORQUE)
                        self.speed = self.speed + push / .1 / RATE / 10
                        self.guess = self.guess + self.speed / RATE / 10
                q, dq = self.guess, self.speed
            if self.noise:
                gyro = gyro + self.noise * self.rng.uniform(-.2, .2, 3)
                gravity = gravity + self.noise * self.rng.uniform(-.05, .05, 3)
            if self.lean:
                c, s = math.cos(self.lean), math.sin(self.lean)
                gravity = np.array([c * gravity[0] + s * gravity[2], gravity[1], c * gravity[2] - s * gravity[0]])
            target = act(command, gyro, gravity, q, dq)
            if self.n % self.every == 0 or not self.queue:
                self.held = target
            self.n += 1
            self.queue.append(self.held.copy())
            out = self.queue[0]
            if self.ticks:
                out = np.round(out * TICKS_PER_RADIAN) / TICKS_PER_RADIAN
            self.before = self.sent if len(self.queue) > 1 or self.n > 1 else out
            self.sent = out
            return out
        self.policy.act = through

    def step(self):
        """SimRobot.step without the arm and head servos, which stay still here."""
        d = self.data
        if self.on_step:  # filming: take the full step
            return super().step()
        gyro, gravity = self.imu()
        d.ctrl[self._leg_a] = self.policy.act(self.command, gyro, gravity, d.qpos[self._leg_q], d.qvel[self._leg_v])
        mujoco.mj_step(self.model, d, self.substeps)


def trial(setting, command, seed):
    robot = GapRobot(seed, **setting)
    d = robot.data
    d.qpos[robot._leg_q] += robot.rng.uniform(-.03, .03, 12)  # a slightly different start
    robot.walk(*command)
    path, turned, last, limit = [], 0.0, robot.yaw, robot.model.actuator_forcerange[robot._leg_a, 1]
    saturated = 0.0
    for i in range(SECONDS * RATE):
        robot.step()
        yaw = robot.yaw
        turned += (yaw - last + math.pi) % (2 * math.pi) - math.pi
        last = yaw
        r = d.body('body_link').xmat.reshape(3, 3)
        if i >= 200:  # speed in the robot's own frame, after 2 s
            path.append(((r.T @ d.qvel[:3])[0], d.qvel[5]))
        saturated += np.mean(np.abs(d.actuator_force[robot._leg_a]) > .98 * limit)
        if robot.fallen:
            return {'fell': round((i + 1) / RATE, 2)}
    v, w = np.mean(path, axis=0)
    return {'fell': None, 'vx': round(float(v), 4), 'yaw': round(float(w), 4),
            'at_limit': round(float(saturated / (SECONDS * RATE)), 3)}


def summary(rows):
    """Falls, and mean errors of the runs that stayed up."""
    up = [r for r in rows if r['fell'] is None]
    speed = [abs(r['vx'] - COMMANDS[r['command']][0]) for r in up if COMMANDS[r['command']][0]]
    turn = [abs(r['yaw'] - COMMANDS[r['command']][2]) for r in up if COMMANDS[r['command']][2]]
    drift = [abs(r['yaw']) for r in up if not COMMANDS[r['command']][2]]
    mean = lambda x: round(float(np.mean(x)), 3) if x else None  # noqa: E731
    return {'runs': len(rows), 'falls': len(rows) - len(up), 'speed_error': mean(speed), 'turn_error': mean(turn),
            'drift': mean(drift), 'at_limit': mean([r['at_limit'] for r in up])}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--only', nargs='+', choices=SETTINGS, default=list(SETTINGS))
    parser.add_argument('--fresh', action='store_true')
    args = parser.parse_args()
    file = HERE / 'results.json'
    results = json.loads(file.read_text()) if file.exists() and not args.fresh else {}
    for group in args.only:
        for name, setting in SETTINGS[group]:
            key = f'{group}: {name}'
            if key not in results:
                rows = [{'command': c, 'seed': s, **trial(setting, v, s)} for c, v in COMMANDS.items() for s in SEEDS]
                results = json.loads(file.read_text()) if file.exists() and not args.fresh else results
                results[key] = {'setting': setting, **summary(rows), 'trials': rows}
                file.write_text(json.dumps(results, indent=1) + '\n')
            r = results[key]
            print(f"{key:66s} falls {r['falls']:2d}/{r['runs']}  speed error {r['speed_error']} m/s  "
                  f"turn error {r['turn_error']} rad/s  drift {r['drift']}  at limit {r['at_limit']}", flush=True)


if __name__ == '__main__':
    main()
