# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Experiment 013: how high can the robot jump, and land on its feet or not?

    python experiments/013-jump/run.py [minutes of search]     # writes results.json and moves.json

One search for the highest jump that lands standing, one for the highest jump of any kind, for the listed servo and for
other servo speeds and inertias. Each best jump is then tried 100 times with small random differences.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from leaper import ARMATURE, HIGH, LOW, SPEED, TORQUE, Leaper, search  # noqa: E402

TRIALS = 100
CASES = [  # name, torque, speed, inertia
    ('Listed servo', TORQUE, SPEED, ARMATURE),
    ('Listed servo, inertia 0.004', TORQUE, SPEED, .004),
    ('Listed servo, inertia 0.1', TORQUE, SPEED, .1),
    ('Twice the speed', TORQUE, 2 * SPEED, ARMATURE),
    ('Twice the torque', 2 * TORQUE, SPEED, ARMATURE),
    ('Twice both', 2 * TORQUE, 2 * SPEED, ARMATURE),
]


def any_jump(r):
    return 1000 * r['height'] + 200 * r['speed']


def standing_jump(r):
    soft = 1000 * r['height'] + 200 * r['speed']
    return np.where(r['stands'], 1000 + 3 * soft, 300 * r['up_min'] + 100 * r['up'] + np.minimum(soft, 60))


def report(leaper, move, seed=1):
    r = leaper.play(np.tile(move, (TRIALS, 1)), 3.6, np.random.default_rng(seed))
    q = lambda k, scale: [round(float(np.quantile(r[k], x)) * scale, 1) for x in (.1, .5, .9)]
    return {'foot_height_mm_10_50_90': q('height', 1000), 'air_ms_10_50_90': q('air', 1000),
            'takeoff_speed_m_s': round(float(np.median(r['speed'])), 2), 'left_the_floor': int((r['height'] > .002).sum()),
            'stands_after': int(r['stands'].sum()), 'trials': TRIALS}


def best_start(leaper, score, known):
    """The best of the jumps found so far, tried with this servo."""
    if not known:
        return None
    moves = np.array(known)
    return moves[int(np.argmax(score(leaper.play(moves, 3.4))))]


if __name__ == '__main__':
    minutes = float(sys.argv[1]) if len(sys.argv) > 1 else 10
    each = minutes * 60 / (2 * len(CASES))
    old = json.loads((HERE / 'results.json').read_text()) if (HERE / 'results.json').exists() else []
    tried = {(r['servo'], r['aim']): r['jumps_tried'] for r in old}  # a second run goes on from the first
    moves = json.loads((HERE / 'moves.json').read_text()) if (HERE / 'moves.json').exists() else {}
    rows, rng = [], np.random.default_rng(len(old))
    for name, torque, speed, inertia in CASES:
        leaper = Leaper(torque, speed, inertia)
        found = {}
        for kind, score, share in (('must stay standing', standing_jump, 1.2), ('any landing', any_jump, .8)):
            first = best_start(leaper, score, list(moves.values()))
            near = {} if first is None else dict(start=first, spread=(HIGH - LOW) / 12)
            move, _, n = search(leaper, score, each * share, rng, 3.4 if share > 1 else 1.8, best=first, **near)
            moves[f'{name} | {kind}'] = np.round(move, 4).tolist()
            found[kind] = move, n + tried.get((name, kind), 0)
        # a jump that lands standing is also a jump: if it is the higher one, falling does not help
        half = {k: report(leaper, m)['foot_height_mm_10_50_90'][1] for k, (m, _) in found.items()}
        if half['must stay standing'] > half['any landing']:
            found['any landing'] = found['must stay standing'][0], found['any landing'][1]
            moves[f'{name} | any landing'] = moves[f'{name} | must stay standing']
        for kind in ('any landing', 'must stay standing'):
            move, n = found[kind]
            rows.append({'servo': name, 'torque_nm': torque, 'speed_rad_s': round(speed, 2), 'inertia_kg_m2': inertia,
                         'aim': kind, 'jumps_tried': n} | report(leaper, move))
            print(rows[-1], flush=True)
        (HERE / 'results.json').write_text(json.dumps(rows, indent=1) + '\n')
        (HERE / 'moves.json').write_text(json.dumps(moves, indent=1) + '\n')
