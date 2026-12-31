# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Balance trials for the actions, and the highest step and hurdle.

    python experiments/006-actions-and-steps/run.py actions   # trials-actions.csv
    python experiments/006-actions-and-steps/run.py step      # trials-step.csv
    python experiments/006-actions-and-steps/run.py hurdle    # trials-hurdle.csv
    python experiments/006-actions-and-steps/run.py report    # results.json
"""
import csv
import json
import sys
from pathlib import Path

import numpy as np

from moves import ACTIONS, REST, across, feet_across, obstacle_robot, play

HERE = Path(__file__).resolve().parent
SEED, ACTION_TRIALS, HEIGHT_TRIALS = 6, 10, 5
RISE = 0.005   # m between heights


def vary(robot, rng, low):
    """Random floor friction and start angles; returns the friction."""
    friction = float(rng.uniform(low, 1.2))
    for i in range(robot.model.ngeom):
        if robot.model.geom_contype[i] or robot.model.geom(i).name in ('l_foot', 'r_foot'):
            robot.model.geom_friction[i, 0] = friction
    robot.data.qpos[robot._leg_q] += rng.uniform(-0.03, 0.03, 12)
    return friction


def write_rows(name, rows):
    f = out = None
    for row in rows:
        if out is None:
            f = open(HERE / name, 'w', newline='')
            out = csv.DictWriter(f, list(row))
            out.writeheader()
        out.writerow({k: round(v, 4) if isinstance(v, float) else v for k, v in row.items()})
        f.flush()
    f.close()


def actions():
    robot, rng = obstacle_robot(), np.random.default_rng(SEED)
    for name, keys in ACTIONS.items():
        for trial in range(ACTION_TRIALS):
            robot.reset()
            friction = vary(robot, rng, 0.4)
            play(robot, [(1.0, REST)])
            start, worst = robot.position[:2].copy(), [0.0]

            def watch(r):
                slide = float(np.linalg.norm(r.data.site('l_sole').xpos[:2] - sole))
                worst[0] = max(worst[0], slide)
            sole = robot.data.site('l_sole').xpos[:2].copy()
            robot.on_step = watch
            play(robot, keys)
            robot.advance(1.0)
            robot.on_step = None
            yield dict(action=name, trial=trial, friction=friction, fell=int(robot.fallen), end_tilt=robot.tilt,
                       foot_slide_mm=1000 * worst[0], body_shift_mm=1000 * float(np.linalg.norm(robot.position[:2] - start)))


def heights(kind):
    """Raise the obstacle by 5 mm until at least one of five trials fails twice in a row."""
    rng, height, failed = np.random.default_rng(SEED), 0.010, 0
    while failed < 2 and height < 0.1:
        good = 0
        for trial in range(HEIGHT_TRIALS):
            robot = obstacle_robot(kind, height)
            shift = float(rng.uniform(-0.004, 0.004))
            robot.reset(xy=(shift, 0))
            friction = vary(robot, rng, 0.6)
            bar, touched = robot.model.geom('obstacle').id, [0]

            def watch(r):
                if any(bar in pair for pair in r.data.contact.geom[:r.data.ncon]):
                    touched[0] = 1
            robot.on_step = watch
            note = ''
            try:
                feet_across(robot, kind, height)
            except ValueError as error:
                note = 'out of reach: ' + str(error)
            ok = not note and across(robot, kind, height)
            good += ok
            yield dict(height_mm=round(1000 * height), trial=trial, friction=friction, start_mm=1000 * shift, passed=int(ok),
                       fell=int(robot.fallen), touched=touched[0] if kind == 'hurdle' else '', note=note)
        failed = failed + 1 if good < HEIGHT_TRIALS else 0
        height = round(height + RISE, 4)


def report():
    rows = list(csv.DictReader(open(HERE / 'trials-actions.csv')))
    out = {'seed': SEED, 'actions': {}}
    for name in ACTIONS:
        mine = [r for r in rows if r['action'] == name]
        out['actions'][name] = dict(trials=len(mine), falls=sum(int(r['fell']) for r in mine),
                                    seconds=round(sum(k[0] for k in ACTIONS[name]), 1),
                                    worst_foot_slide_mm=round(max(float(r['foot_slide_mm']) for r in mine), 1))
    for kind in ('step', 'hurdle'):
        levels = {}
        for r in csv.DictReader(open(HERE / f'trials-{kind}.csv')):
            levels.setdefault(int(r['height_mm']), []).append(int(r['passed']))
        first_bad = min((h for h, p in levels.items() if not all(p)), default=None)
        works = [h for h, p in levels.items() if all(p) and (first_bad is None or h < first_bad)]
        out[kind] = dict(highest_mm=max(works, default=0), passed={h: f'{sum(p)} of {len(p)}' for h, p in levels.items()})
    (HERE / 'results.json').write_text(json.dumps(out, indent=1) + '\n')
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    for part in sys.argv[1:] or ['actions', 'step', 'hurdle', 'report']:
        if part == 'report':
            report()
        else:
            write_rows(f'trials-{part}.csv', actions() if part == 'actions' else heights(part))
