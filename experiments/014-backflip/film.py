# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""The study film of experiment 014. python experiments/014-backflip/film.py <out.mp4>"""
import json
import math
import runpy
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / '013-jump'), str(HERE.parents[1])]
from issr_ainex import study_film as sf  # noqa: E402
from leaper import SETTLE, SPEED, TORQUE  # noqa: E402

JUMP = runpy.run_path(str(HERE.parent / '013-jump' / 'film.py'), run_name='jump_film')
ROWS = json.loads((HERE / 'results.json').read_text())
MOVES = json.loads((HERE / 'moves.json').read_text())
ROWS.sort(key=lambda r: r['servo_strength'])
GOOD = [r for r in ROWS if r['landed_standing'] >= 90]
FIRST = GOOD[0] if GOOD else max(ROWS, key=lambda r: r['landed_standing'])
times = lambda r: f'{r["servo_strength"]:g} times'


def flip(k, seconds=3.4):
    return JUMP['Jump'](f'{k:g}', k * TORQUE, k * SPEED, seconds=seconds, moves=MOVES, upright=False)


def part_title():
    j = flip(FIRST['servo_strength'])
    scene = JUMP['stage'](False)
    moments = [j.takeoff + u * (j.landing - j.takeoff) for u in (.0, .5)]
    picture = scene.shot(j.q[j.at(moments[1])], sf.camera([.5 * j.q[j.at(moments[1])][0], 0, j.q[j.at(moments[1])][2] - .12], 1.45, 118, -4))
    own = ROWS[0]
    yield from sf.title(picture, 'What would AiNex need to do a backflip?', 'Hiwonder AiNex, 2.35 kg, in simulation. A standing backflip, no run-up.',
                        [(f'With its own servos: {own["landed_standing"]} of {own["trials"]} landed.', sf.RED),
                         (f'With leg servos {times(FIRST)} as strong and as fast: {FIRST["landed_standing"]} of {FIRST["trials"]} landed.', sf.GREEN)])


def part_steps():
    yield from sf.steps('How the test works', [
        ('Robot', 'Same AiNex, same weight, same 24 joints', 'only the leg servos are changed'),
        ('Servos', 'Torque and top speed are raised together', f'from {TORQUE} Nm and {SPEED:.1f} rad/s to {ROWS[-1]["servo_strength"]:g} times that'),
        ('Search', 'The computer looks for a backflip for each servo', f'{sum(r["moves_tried"] for r in ROWS):,} moves tried in all'),
        ('Pass', 'One full turn, feet first, then standing still', 'nothing but the feet may touch the floor'),
        ('Repeat', 'The best move is done 100 times', 'mass, grip, strength and start differ a little')],
        'Landed: it turned over, touched down with its feet only and stands still.', 'Every number is out of 100 trials.')


def one(r, words, tag):
    k = r['servo_strength']
    yield from JUMP['show'](flip(k), words, tag, view=(1.15, 97, -4), top_mm=max(100, 100 * math.ceil(flip(k).low.max() / 100)), slow=.15, torque=k * TORQUE, speed=k * SPEED)


def part_own():
    r = ROWS[0]
    yield from one(r, [('First with its own servos', f'{TORQUE} Nm and {SPEED:.1f} rad/s. This is the best move the search found.'),
                       (f'Only {r["air_ms"]} ms in the air', 'There is no time to turn.'),
                       ('No backflip', f'{r["landed_standing"]} of {r["trials"]} trials landed.')], ('FAILED', sf.RED))


def part_strong():
    r = FIRST
    yield from one(r, [(f'Now with leg servos {times(r)} as strong and as fast', f'{r["torque_nm"]:.1f} Nm and {r["speed_rad_s"]:.0f} rad/s. Everything else is the same.'),
                       (f'{r["air_ms"]} ms in the air, one full turn', f'It leaves the floor at {r["takeoff_speed_m_s"]:.1f} m/s.'),
                       ('Lands on its feet and stays standing', f'{r["landed_standing"]} of {r["trials"]} trials landed.')], ('LANDED', sf.GREEN))


def part_all():
    """All servos at once, the pushes lined up, six times slower."""
    flips = [flip(r['servo_strength']) for r in ROWS]
    scene = JUMP['stage'](False)
    scene.model.mat('floor').reflectance = 0
    n = len(ROWS)
    columns = -(-n // 2)
    size = ((sf.W - 20 * (columns + 1)) // columns, 376)
    begin, end, slow = -.30, .95, 5
    for f in range(0, round((end - begin) * slow * sf.FPS), 2):
        now = begin + f / sf.FPS / slow
        tiles = []
        for r, j in zip(ROWS, flips):
            i = j.at(max(j.takeoff + now, 0))
            picture = scene.shot(j.q[i], sf.camera([.5 * j.q[i][0], 0, .20], 1.35, 97, -5), size, shadows=False)
            good, over = r['landed_standing'] >= 90, now > .75
            tiles.append((picture, times(r), f'{r["landed_standing"]} of 100 landed' if over else f'{r["torque_nm"]:.1f} Nm',
                          (sf.GREEN if good else sf.AMBER if r['landed_standing'] else sf.RED) if over else None))
        image = sf.mosaic('The best move found for each servo strength', tiles, columns, foot=f'{slow} times slower')
        yield image
        yield image
    yield from sf.hold(image, 2.5)


def part_bars():
    yield from sf.bars('How strong must the leg servos be?', 'backflips landed out of 100, against strength and speed of the leg servos', [r['landed_standing'] for r in ROWS],
                       [f'{times(r)}: {r["torque_nm"]:.1f} Nm' for r in ROWS], '',
                       f'{FIRST["torque_nm"]:.1f} Nm and {FIRST["speed_rad_s"]:.0f} rad/s at hip, knee and ankle landed {FIRST["landed_standing"]} of 100. Less than that hardly ever did.', 100, 6.5,
                       [sf.GREEN if r['landed_standing'] >= 90 else sf.AMBER for r in ROWS], 0)


def part_limits():
    yield from sf.notes('Test conditions', [
        'MuJoCo simulation. 100 trials for every servo strength.',
        'Robot weight 2.35 kg for every servo.',
        'The move is played from start to end without correction in the air.',
        'Weight, servo force, floor grip and starting pose change a little in every trial.'],
        ['Robot shapes from Hiwonder. Physics by MuJoCo.', 'Simulation study by ISSR Labs. issr.co.in'])


if __name__ == '__main__':
    sf.main(['title', 'steps', 'own', 'strong', 'all', 'bars', 'limits'], globals(), ('all', 'strong', 'own'))
