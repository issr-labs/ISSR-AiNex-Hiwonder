# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""The study film of experiment 016. python experiments/016-rough-ground/film.py <out.mp4>"""
import json
import math
import runpy
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1])]
from issr_ainex import study_film as sf  # noqa: E402
from issr_ainex.arena import arena_model  # noqa: E402
from issr_ainex.robot import SimRobot  # noqa: E402

RUN = runpy.run_path(str(HERE / 'run.py'), run_name='rough_ground')
ROWS = json.loads((HERE / 'results.json').read_text())
UNIT = {'uphill': '{}° uphill', 'downhill': '{}° downhill', 'across': '{}° across the slope', 'slippery': 'grip {:.2f}', 'uneven': 'tiles up to {} mm', 'flat': 'flat'}
name = lambda r: UNIT[r['ground']].format(r['value'])


def row(kind, value):
    return next(r for r in ROWS if (r['ground'], r['value']) == (kind, value))


def recorded(kind, value, number, seconds=8.0):
    rng = np.random.default_rng(1000 + number)
    robot = SimRobot(model=RUN['build'](kind, value, rng, model_of=lambda spec: arena_model(spec, azimuth=140)))
    robot.model.vis.quality.shadowsize = 2048
    RUN['prepare'](robot, kind, value, rng)
    states, fell = [], None
    robot.on_step = lambda r: states.append(r.data.qpos.copy())
    for i in range(round(seconds * 100)):
        robot.step()
        if robot.fallen and fell is None:
            fell = (i + 1) / 100
        if fell and (i + 1) / 100 > fell + .7:
            break
    return robot.model, states, fell




def picture_of(scene, kind, value, q, size):
    """In the slope scenes gravity leans and the floor stays level; the picture is turned so that down is down again."""
    if kind not in ('uphill', 'downhill', 'across'):
        return scene.shot(q, sf.camera([q[0], q[1], .12], 1.0, 118, -13), size, shadows=False)
    from PIL import Image
    g = scene.model.opt.gravity
    azimuth, turn = (180, -math.copysign(value, g[1])) if kind == 'across' else (90, value if kind == 'uphill' else -value)
    big = (int(size[0] * 1.2) // 8 * 8, int(size[1] * 1.45) // 8 * 8)
    picture = scene.shot(q, sf.camera([q[0], q[1], .14], 1.25, azimuth, -7), big, shadows=False).rotate(turn, resample=Image.BICUBIC)
    left, top = (big[0] - size[0]) // 2, (big[1] - size[1]) // 2
    return picture.crop((left, top, left + size[0], top + size[1]))


def part_title():
    model, states, fell = recorded('uneven', 9, 1, 4.5)
    scene, q = sf.Replay(model), states[-1]
    picture = scene.shot(q, sf.camera([q[0] + .05, q[1], .07], .85, 140, -14))
    safe = [r for r in ROWS if r['ground'] == 'uneven' and r['falls'] == 0]
    bad = max(ROWS, key=lambda r: (r['falls'], -r['value']))
    lines = []
    if safe:
        lines.append((f'Uneven tiles up to {max(r["value"] for r in safe)} mm: no falls in {safe[0]["trials"]} walks.', sf.GREEN))
    lines.append((f'Worst ground: {name(bad)}, {bad["falls"]} falls in {bad["trials"]} walks.', sf.RED if bad['falls'] else sf.GREEN))
    yield from sf.title(picture, 'How rough can the ground be?', 'Hiwonder AiNex walking in simulation: slopes, slippery floors and uneven tiles.', lines)


def part_steps():
    yield from sf.steps('How the test works', [
        ('Walk', 'Forward at 0.15 m/s for 8 s', 'the same walking as on a flat floor'),
        ('Slope', 'Uphill, downhill and across', '4°, 8° and 12°'),
        ('Slip', 'Less and less grip', 'friction 0.20, 0.10 and 0.05. Rubber on tiles is about 0.6'),
        ('Uneven', 'Floor of 60 mm tiles of random height', 'up to 3, 6, 9 and 12 mm'),
        ('Count', 'Did it fall, and how fast did it get on?', f'{ROWS[0]["trials"]} walks on every ground')],
        'It walks by feel: its own tilt and joints, without looking at the ground.', 'A fall: the body leans more than 45° or drops below 13 cm.')


def grid(kinds, heading, columns=2, number=1):
    count = len(kinds)
    rows = -(-count // columns)
    size = ((sf.W - 20 * (columns + 1)) // columns, (sf.H - 240) // rows - 45)
    sets = []
    for kind, value in kinds:
        model, states, fell = recorded(kind, value, number)
        scene = sf.Replay(model)
        model.mat('floor').reflectance = 0
        sets.append((row(kind, value), scene, states, fell))
    for f in range(0, int(8.0 * sf.FPS / 1.25), 2):
        i = f * 5
        tiles = []
        for r, scene, states, fell in sets:
            q = states[min(i, len(states) - 1)]
            picture = picture_of(scene, r['ground'], r['value'], q, size)
            over = i >= 780 or (fell and i > fell * 100 + 60)
            colour = (sf.GREEN if r['falls'] == 0 else sf.RED if r['falls'] > r['trials'] / 2 else sf.AMBER) if over else None
            tiles.append((picture, name(r), f'{r["falls"]} of {r["trials"]} fell' if over else '', colour))
        image = sf.mosaic(heading, tiles, columns, foot='1.25 times speed')
        yield image
        yield image
    yield from sf.hold(image, 2.2)


def part_uneven():
    yield from grid([('uneven', v) for v in (3, 6, 9, 12)], 'Uneven floor: tiles of random height')


def part_slope():
    yield from grid([(k, v) for v in (4, 8, 12) for k in ('uphill', 'downhill', 'across')], 'Slopes of 4°, 8° and 12°', 3)


def part_slip():
    yield from grid([('slippery', v) for v in (.20, .10, .05)], 'Slippery floor', 3)


def part_bars():
    rows = [r for r in ROWS if r['speed_m_s'] is not None]
    values = [max(0.0, r['speed_m_s']) for r in rows]
    short = {'uphill': 'up', 'downhill': 'down', 'across': 'across', 'slippery': 'grip', 'uneven': 'tiles', 'flat': 'flat'}
    names = [f'{short[r["ground"]]} {r["value"]:g}' if r['ground'] != 'flat' else 'flat' for r in rows]
    slow = min(rows, key=lambda r: r['speed_m_s'])
    yield from sf.bars('How much does the ground slow it down?', 'forward speed in m/s, walks without a fall; told to walk at 0.15 m/s', values, names, 'm/s',
                       f'Going up 4° halves the speed. Going up 8° it falls or slides back.', math.ceil(max(values) * 10 + .2) / 10, 7,
                       [sf.GREEN if r['falls'] == 0 else sf.AMBER if r['falls'] <= r['trials'] / 2 else sf.RED for r in rows])


def part_results():
    out = []
    for kind, label in (('flat', 'Flat floor'), ('uphill', 'Uphill 4°, 8°, 12°'), ('downhill', 'Downhill 4°, 8°, 12°'), ('across', 'Across a slope 4°, 8°, 12°'),
                        ('slippery', 'Grip 0.20, 0.10, 0.05'), ('uneven', 'Tiles up to 3, 6, 9, 12 mm')):
        part = [r for r in ROWS if r['ground'] == kind]
        worst = max(r['falls'] for r in part)
        out.append((label, ', '.join(str(r['falls']) for r in part) + f' falls in {part[0]["trials"]} walks each',
                    sf.GREEN if worst == 0 else sf.RED if worst > part[0]['trials'] / 2 else sf.AMBER))
    yield from sf.results('Results', out, 7)


def part_limits():
    yield from sf.notes('Test conditions', [
        'MuJoCo simulation, straight ahead, told to walk at 0.15 m/s for 8 s.',
        'Tiles of 60 mm, fixed to the floor, each with a random height.',
        'Grip 0.05 is about as slippery as wet ice.',
        '20 walks on every ground.'],
        ['Walking controller from AiNexGym. Robot shapes from Hiwonder. Physics by MuJoCo.', 'Simulation study by ISSR Labs. issr.co.in'])


if __name__ == '__main__':
    sf.main(['title', 'steps', 'uneven', 'slope', 'slip', 'bars', 'results', 'limits'], globals(), ('uneven', 'slope', 'slip'))
