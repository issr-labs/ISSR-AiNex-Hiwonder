# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Search over step length, period and foot lift of ISSR's own gait, then a test on changing floors.

    python experiments/005-gait-optimisation/run.py grid     # 75 gaits, trials-grid.csv
    python experiments/005-gait-optimisation/run.py refine   # sway and hip height of the fastest, trials-refine.csv
    python experiments/005-gait-optimisation/run.py test     # chosen gait, Hiwonder's numbers and the policy, trials-test.csv
    python experiments/005-gait-optimisation/run.py torque   # the same with 3.43 Nm leg servos, trials-torque.csv
    python experiments/005-gait-optimisation/run.py report   # results.json
"""
import csv
import itertools
import json
import math
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from issr_ainex.gait import HIWONDER, Gait, GaitWalker  # noqa: E402
from issr_ainex.robot import SimRobot  # noqa: E402

SEED, TEST_TRIALS = 5, 20
STEPS, PERIODS, LIFTS = (.02, .03, .04, .05, .06), (.4, .6, .8, 1.0, 1.5), (.01, .02, .03)
SWAYS, DROPS = (.010, .015, .020, .030), (.020, .025, .035)
FIELDS = ['name', 'step_length', 'period', 'lift', 'sway', 'drop', 'friction', 'commanded', 'speed', 'drift', 'tilt', 'fell_at']


def trial(robot, gait, name='own gait', seconds=6.0, rng=None):
    """Speed over the ground along the starting direction, after 1.5 s of walking to settle. gait None is the policy at 0.25 m/s."""
    friction, start = 1.0, 0.0
    robot.reset()
    if rng is not None:
        friction, start = float(rng.uniform(0.4, 1.2)), float(rng.uniform(-math.pi, math.pi))
        robot.reset(yaw=start)
        robot.data.qpos[robot._leg_q] += rng.uniform(-0.05, 0.05, 12)
    for part in ('floor', 'l_foot', 'r_foot'):
        robot.model.geom(part).friction[0] = friction
    row = dict.fromkeys(FIELDS, '') | dict(name=name, friction=friction)
    if gait:
        row |= {k: getattr(gait, k) for k in ('step_length', 'period', 'lift', 'sway', 'drop')} | dict(commanded=gait.speed)
        walker = GaitWalker(robot, gait)
        walker.heading = start
        walker.stand(1.0)
        step = walker.step
    else:
        row['commanded'] = 0.25
        robot.walk(0.25, heading=start)
        robot.advance(1.0)
        step = robot.step
    tilt, mark = 0.0, None
    for i in range(round((seconds + 1.5) * 100)):
        step()
        tilt = max(tilt, robot.tilt)
        if i == 149:
            mark = robot.position[:2].copy()
        if robot.fallen:
            return row | dict(fell_at=(i + 1) / 100, tilt=tilt)
    dx, dy = robot.position[:2] - mark
    c, s = math.cos(start), math.sin(start)
    return row | dict(speed=(c * dx + s * dy) / seconds, drift=-s * dx + c * dy, tilt=tilt)


def write_rows(name, rows):
    with open(HERE / name, 'w', newline='') as f:
        out = csv.DictWriter(f, FIELDS)
        out.writeheader()
        for row in rows:
            out.writerow({k: round(v, 4) if isinstance(v, float) else v for k, v in row.items()})
            f.flush()


def read(name):
    return list(csv.DictReader(open(HERE / name)))


def gait_of(row):
    return Gait(**{k: float(row[k]) for k in ('step_length', 'period', 'lift', 'sway', 'drop')})


def fastest(name, count):
    return sorted((r for r in read(name) if not r['fell_at']), key=lambda r: -float(r['speed']))[:count]


def grid():
    robot = SimRobot()
    for step, period, lift in itertools.product(STEPS, PERIODS, LIFTS):
        yield trial(robot, Gait(step_length=step, period=period, lift=lift), seconds=4.0)


def refine():
    robot = SimRobot()
    for row in fastest('trials-grid.csv', 5):
        for sway, drop in itertools.product(SWAYS, DROPS):
            yield trial(robot, replace(gait_of(row), sway=sway, drop=drop), seconds=4.0)


def test():
    """20 trials each with random floor friction 0.4 to 1.2, start direction and start angles.
    Candidates are the fastest refined version of each of the five gaits; the chosen one is the fastest that never fell."""
    robot, best = SimRobot(), {}
    for r in fastest('trials-refine.csv', 999):
        best.setdefault((r['step_length'], r['period'], r['lift']), r)
    runs = [(f'candidate {i + 1}', gait_of(r)) for i, r in enumerate(best.values())]
    for name, gait in runs + [('hiwonder numbers', HIWONDER), ('policy', None)]:
        rng = np.random.default_rng(SEED)
        for _ in range(TEST_TRIALS):
            yield trial(robot, gait, name, rng=rng)


def torque():
    """The chosen gait and the policy with the servo's listed stall torque, 3.43 Nm, in place of 4 Nm. 6 trials each."""
    robot = SimRobot()
    robot.model.actuator_forcerange[robot._leg_a] = -3.43, 3.43
    chosen = next(r for r in read('trials-test.csv') if r['name'] == json.loads((HERE / 'results.json').read_text())['chosen'])
    for name, gait in (('chosen gait', gait_of(chosen)), ('policy', None)):
        rng = np.random.default_rng(SEED)
        for _ in range(6):
            yield trial(robot, gait, name, rng=rng)


def report():
    grid_rows, out = read('trials-grid.csv'), {'seed': SEED, 'test': {}}
    out['grid'] = dict(gaits=len(grid_rows), fell=sum(bool(r['fell_at']) for r in grid_rows))
    out['refine'] = dict(gaits=len(read('trials-refine.csv')), fell=sum(bool(r['fell_at']) for r in read('trials-refine.csv')))
    groups = {}
    for r in read('trials-test.csv'):
        groups.setdefault(r['name'], []).append(r)
    for name, rows in groups.items():
        up = [r for r in rows if not r['fell_at']]
        speeds = [float(r['speed']) for r in up]
        out['test'][name] = dict(
            trials=len(rows), falls=len(rows) - len(up), commanded=float(rows[0]['commanded']),
            speed_mean=round(float(np.mean(speeds)), 3) if up else None, speed_min=round(min(speeds), 3) if up else None,
            speed_max=round(max(speeds), 3) if up else None, worst_tilt_deg=round(max(float(r['tilt']) for r in rows), 1),
            **{k: float(rows[0][k]) for k in ('step_length', 'period', 'lift', 'sway', 'drop') if rows[0][k]})
    if (HERE / 'trials-torque.csv').exists():
        out['torque_3.43_Nm'] = {}
        for name in ('chosen gait', 'policy'):
            rows = [r for r in read('trials-torque.csv') if r['name'] == name]
            speeds = [float(r['speed']) for r in rows if not r['fell_at']]
            out['torque_3.43_Nm'][name] = dict(trials=len(rows), falls=len(rows) - len(speeds),
                                               speed_mean=round(float(np.mean(speeds)), 3) if speeds else None)
    safe = {n: t for n, t in out['test'].items() if n.startswith('candidate') and t['falls'] == 0}
    out['chosen'] = max(safe, key=lambda n: safe[n]['speed_mean']) if safe else None
    (HERE / 'results.json').write_text(json.dumps(out, indent=1) + '\n')
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    parts = sys.argv[1:] or ['grid', 'refine', 'test', 'report', 'torque', 'report']
    for part in parts:
        if part == 'report':
            report()
        else:
            write_rows(f'trials-{part}.csv', {'grid': grid, 'refine': refine, 'test': test, 'torque': torque}[part]())
