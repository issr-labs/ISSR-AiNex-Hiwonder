# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Experiment 014: how strong must the leg servos be for a standing backflip?

    python experiments/014-backflip/run.py [minutes]     # writes results.json and moves.json

Torque and top speed of the leg servos are multiplied by the same number. For each strength a search looks for a move that
turns the body once backwards and lands standing. The best move is then tried 100 times with small random differences.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / '013-jump'))
from leaper import ARMATURE, HIGH, LOW, SPEED, START, TORQUE, Leaper, search  # noqa: E402

TRIALS = 100
TIMES = (5, 4, 3, 2.5, 2, 1.5, 1)  # strongest first; each search starts from the move found before
FIRST = START.copy()
FIRST[[6, 7, 8]] = -1.9, 2.0, .6  # tucked in the air
FIRST[[3, 4, 5]] = .4, .1, .5  # hips pushed forward
FIRST[15] = -1.5


def flip(r):
    """More turn, more height, then landing upright, then standing still."""
    turn = np.clip(r['back'] / (2 * math.pi), -.5, 1.0)
    over = np.maximum(r['back'] / (2 * math.pi) - 1.15, 0)
    whole = (r['back'] > 1.7 * math.pi) & (r['air'] > .1)
    s = 400 * turn - 300 * over + 60 * r['speed'] + 100 * r['height']
    return np.where(whole, s + 300 * (1 + r['up']) + 900 * r['trunk'] + 1000 * r['stands'], s)


def second_pass(k, start, seconds, rng, trials=6):
    """Search again near a known move, scored on several trials with random differences, so that the landing is reliable."""
    import time
    leaper = Leaper(k * TORQUE, k * SPEED, ARMATURE, upright=False)
    mean, wide, best, top, n, until = start.copy(), (HIGH - LOW) / 30, start.copy(), -np.inf, 0, time.time() + seconds
    while time.time() < until:
        moves = np.clip(rng.normal(mean, wide, (12, len(LOW))), LOW, HIGH)
        moves[0] = best
        score = flip(leaper.play(np.repeat(moves, trials, 0), 3.0, rng)).reshape(12, trials).mean(1)
        n += 12
        order = np.argsort(score)[::-1]
        if score[order[0]] > top or order[0] == 0:
            best, top = moves[order[0]].copy(), score[order[0]]
        mean, wide = .4 * mean + .6 * moves[order[:3]].mean(0), .5 * wide + .5 * moves[order[:3]].std(0) + .003 * (HIGH - LOW)
    return leaper, best, n


def measure(leaper, k, move, tried):
    r = leaper.play(np.tile(move, (TRIALS, 1)), 3.6, np.random.default_rng(1))
    full = r['back'] > 1.7 * math.pi
    return {'servo_strength': k, 'torque_nm': round(k * TORQUE, 2), 'speed_rad_s': round(k * SPEED, 1), 'moves_tried': tried, 'trials': TRIALS,
            'landed_standing': int((full & r['stands']).sum()), 'turned_once': int(full.sum()),
            'turn_deg_median': round(float(np.degrees(np.median(r['back'])))), 'takeoff_speed_m_s': round(float(np.median(r['speed'])), 2),
            'air_ms': round(float(np.median(r['air'])) * 1000), 'foot_height_mm': round(float(np.median(r['height'])) * 1000)}


if __name__ == '__main__':
    if '--again' in sys.argv:  # run.py --again 5 4.5 4 --seconds 80: second pass, each strength from the best move of the one before
        ks = [float(v) for v in sys.argv[2:sys.argv.index('--seconds')]]
        seconds, rng = float(sys.argv[-1]), np.random.default_rng(99)
        rows, moves = json.loads((HERE / 'results.json').read_text()), json.loads((HERE / 'moves.json').read_text())
        start = np.array(moves[f'{ks[0]:g}'])
        for k in ks:
            leaper, start, n = second_pass(k, start, seconds, rng)
            old = next((r for r in rows if r['servo_strength'] == k), None)
            new = measure(leaper, k, start, n + (old['moves_tried'] if old else 0))
            print(new, flush=True)
            if old and old['landed_standing'] > new['landed_standing']:
                old['moves_tried'] = new['moves_tried']
            else:
                rows = [r for r in rows if r['servo_strength'] != k] + [new]
                moves[f'{k:g}'] = np.round(start, 4).tolist()
            (HERE / 'results.json').write_text(json.dumps(rows, indent=1) + '\n')
            (HERE / 'moves.json').write_text(json.dumps(moves, indent=1) + '\n')
        sys.exit()
    minutes = float(sys.argv[1]) if len(sys.argv) > 1 else 10
    rows, moves, best = [], {}, None
    for i, k in enumerate(TIMES):
        rng = np.random.default_rng(10 + i)
        leaper = Leaper(k * TORQUE, k * SPEED, ARMATURE, upright=False)
        start = FIRST if best is None else best
        spread = (HIGH - LOW) / (4 if best is None else 7)
        seconds = minutes * 60 * (.28 if i == 0 else .12)
        best, _, n = search(leaper, flip, seconds, rng, 3.0, start, spread, best=best)
        rows.append(measure(leaper, k, best, n))
        moves[f'{k:g}'] = np.round(best, 4).tolist()
        print(rows[-1], flush=True)
        (HERE / 'results.json').write_text(json.dumps(rows, indent=1) + '\n')
        (HERE / 'moves.json').write_text(json.dumps(moves, indent=1) + '\n')
