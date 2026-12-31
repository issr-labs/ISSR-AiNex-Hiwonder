# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Walking and push trials with the reused AiNexGym policy.

    python experiments/004-walking/run.py walk     # writes trials-walk.csv, about 2 minutes
    python experiments/004-walking/run.py push     # writes trials-push.csv, about 3 minutes
    python experiments/004-walking/run.py report   # writes results.json from the two files
"""
import csv
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from issr_ainex.robot import SimRobot  # noqa: E402

SEED, TRIALS, SECONDS = 4, 12, 10.0
COMMANDS = {
    'stand': (0, 0, 0), 'forward 0.10': (.10, 0, 0), 'forward 0.15': (.15, 0, 0), 'forward 0.25': (.25, 0, 0),
    'back 0.10': (-.10, 0, 0), 'left 0.05': (0, .05, 0), 'right 0.05': (0, -.05, 0),
    'turn left 0.5': (0, 0, .5), 'turn right 0.5': (0, 0, -.5)}
DIRECTIONS = {'front': (-1, 0), 'back': (1, 0), 'left': (0, -1), 'right': (0, 1)}
PHASES = (0.0, 0.25, 0.5, 0.75)  # moment of the push in the 1 s gait cycle
STEP = 1.0  # N


def set_friction(robot, value):
    for name in ('floor', 'l_foot', 'r_foot'):
        robot.model.geom(name).friction[0] = value


def walk_trial(robot, rng, command):
    """10 s of walking; the first 2 s are left out of the speeds. Heading is held for straight walks."""
    friction, start = float(rng.uniform(0.4, 1.2)), float(rng.uniform(-math.pi, math.pi))
    robot.reset(yaw=start)
    set_friction(robot, friction)
    noise = rng.uniform(-0.05, 0.05, 12)
    robot.data.qpos[robot._leg_q] += noise
    turning = command[2] != 0
    robot.walk(*command, heading=None if turning or not any(command) else start)
    turned, last, tilt, mark = 0.0, start, 0.0, None
    for i in range(round(SECONDS * 100)):
        robot.step()
        y = robot.yaw
        turned += (y - last + math.pi) % (2 * math.pi) - math.pi
        last, tilt = y, max(tilt, robot.tilt)
        if i == 199:
            mark = robot.position[:2].copy(), turned
        if robot.fallen:
            return dict(friction=friction, fell_at=(i + 1) / 100, vx='', vy='', yaw_rate='', heading_error='', tilt=tilt)
    t = SECONDS - 2
    c, s = math.cos(start), math.sin(start)
    dx, dy = robot.position[:2] - mark[0]
    return dict(friction=friction, fell_at='', vx=(c * dx + s * dy) / t, vy=(-s * dx + c * dy) / t,
                yaw_rate=(turned - mark[1]) / t, heading_error='' if turning else math.degrees(abs(turned)), tilt=tilt)


def push_survived(robot, walking, axis, force, phase):
    robot.reset()
    set_friction(robot, 1.0)
    robot.walk(0.15 if walking else 0.0, 0, 0, heading=0.0 if walking else None)
    robot.advance(3 + phase)
    body = robot.model.body('body_link').id
    # the robot faces +x within a few degrees, so world axes are the robot's front, back, left and right
    robot.data.xfrc_applied[body, :2] = force * np.array(axis)
    robot.advance(0.1)
    robot.data.xfrc_applied[body, :] = 0
    for _ in range(300):
        robot.step()
        if robot.fallen:
            return False
    return True


def write_rows(name, fields, rows):
    with open(HERE / name, 'w', newline='') as f:
        out = csv.DictWriter(f, fields)
        out.writeheader()
        for row in rows:
            out.writerow({k: round(v, 4) if isinstance(v, float) else v for k, v in row.items()})
            f.flush()


def walk_rows():
    robot, rng = SimRobot(), np.random.default_rng(SEED)
    for label, command in COMMANDS.items():
        for trial in range(TRIALS):
            yield dict(command=label, trial=trial, **walk_trial(robot, rng, command))


def push_rows():
    """Raise the push by 1 N until the robot falls in at least one of four moments of the gait cycle."""
    robot = SimRobot()
    for mode in ('standing', 'walking'):
        for direction, axis in DIRECTIONS.items():
            force, alive = 3 * STEP, True
            while alive and force <= 60:
                for phase in PHASES:
                    ok = push_survived(robot, mode == 'walking', axis, force, phase)
                    alive &= ok
                    yield dict(mode=mode, push_from=direction, force=force, phase=phase, survived=int(ok))
                force += STEP


def report():
    walks = defaultdict(list)
    for r in csv.DictReader(open(HERE / 'trials-walk.csv')):
        walks[r['command']].append(r)
    out = {'seed': SEED, 'seconds': SECONDS, 'walk': {}, 'push': {}}
    for label, rows in walks.items():
        up = [r for r in rows if not r['fell_at']]
        mean = lambda k: round(float(np.mean([float(r[k]) for r in up])), 3) if up and up[0][k] else None
        out['walk'][label] = dict(trials=len(rows), falls=len(rows) - len(up), vx=mean('vx'), vy=mean('vy'),
                                  yaw_rate=mean('yaw_rate'), heading_error_deg=mean('heading_error'),
                                  worst_tilt_deg=round(max(float(r['tilt']) for r in rows), 1))
    pushes = defaultdict(lambda: defaultdict(list))
    for r in csv.DictReader(open(HERE / 'trials-push.csv')):
        pushes[r['mode'], r['push_from']][float(r['force'])].append(int(r['survived']))
    for (mode, direction), levels in pushes.items():
        good = [f for f, s in levels.items() if all(s)]
        bad = [f for f, s in levels.items() if not all(s)]
        out['push'].setdefault(mode, {})[direction] = dict(survives_N=max(good, default=0), falls_N=min(bad, default=None),
                                                           falls_in=f'{levels[min(bad)].count(0)} of 4 moments' if bad else None)
    (HERE / 'results.json').write_text(json.dumps(out, indent=1) + '\n')
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    part = sys.argv[1] if len(sys.argv) > 1 else 'all'
    if part in ('walk', 'all'):
        write_rows('trials-walk.csv', ['command', 'trial', 'friction', 'fell_at', 'vx', 'vy', 'yaw_rate', 'heading_error', 'tilt'], walk_rows())
    if part in ('push', 'all'):
        write_rows('trials-push.csv', ['mode', 'push_from', 'force', 'phase', 'survived'], push_rows())
    if part in ('report', 'all'):
        report()
