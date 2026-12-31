# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""The study film of experiment 013. python experiments/013-jump/film.py <out.mp4>"""
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1])]
from issr_ainex import SCENE, study_film as sf  # noqa: E402
from issr_ainex.arena import arena_model  # noqa: E402
from issr_ainex.policy import LEGS  # noqa: E402
from leaper import ARMATURE, KP, SETTLE, SPEED, TORQUE, Leaper  # noqa: E402

ROWS = json.loads((HERE / 'results.json').read_text())
MOVES = json.loads((HERE / 'moves.json').read_text())
STAND, ANY = 'must stay standing', 'any landing'


def row(servo, aim):
    return next(r for r in ROWS if (r['servo'], r['aim']) == (servo, aim))


def height(r):
    return r['foot_height_mm_10_50_90'][1]


def stage(height_scale=True):
    spec = mujoco.MjSpec.from_file(str(SCENE))
    if height_scale:
        sf.ruler(spec, -.15, .02, .24, azimuth=0)
    return sf.Replay(arena_model(spec, azimuth=90))


class Jump:
    def __init__(self, name, torque=TORQUE, speed=SPEED, inertia=ARMATURE, seconds=3.2, moves=MOVES, upright=True):
        leaper = Leaper(torque, speed, inertia, upright=upright)
        r = leaper.play(np.array([moves[name]]), seconds, states=True)
        a, m = leaper.adr, leaper.model
        self.r, state, sensor = r, r['state'][0], r['sensor'][0]
        self.q, self.dt = state[:, 1:1 + m.nq], leaper.dt
        self.t = np.arange(len(self.q)) * self.dt
        self.low = np.stack([sensor[:, a[f'{s}_corner{i}']][:, 2] for s in 'lr' for i in range(4)], -1).min(-1) * 1000
        self.com = sensor[:, a['com']][:, 2]
        k = LEGS.index('l_knee')
        goal, q, v = r['ctrl'][0][:, leaper.legs[k]], self.q[:, leaper.robot._leg_q[k]], state[:, 1 + m.nq + leaper.robot._leg_v[k]]
        # what the motor gives at the joint: the servo's push less its own back voltage
        self.knee = np.clip(KP * (goal - q) - .3 * v, -torque, torque) - torque / speed * v
        self.speed = v
        self.takeoff, self.landing = float(r['takeoff'][0]), float(r['landing'][0])

    def at(self, seconds):
        return min(int(seconds / self.dt), len(self.t) - 1)


def graphs(jump, top_mm=60, torque=TORQUE, speed=SPEED):
    n = jump.at(min(jump.landing + .8, jump.t[-1])) + 1
    t, x0, x1 = jump.t[:n], 1292, 1908
    return [sf.Graph((x0, 12, x1, 270), 'Height of the feet', t, np.maximum(jump.low[:n], 0), 'mm', 0, top_mm, digits=0),
            sf.Graph((x0, 280, x1, 538), 'Height of the body mass', t, jump.com[:n] * 1000, 'mm', 80, max(280, 50 * np.ceil(jump.com[:n].max() * 1000 / 50)), digits=0),
            sf.Graph((x0, 548, x1, 806), 'Left knee: push', t, jump.knee[:n], 'Nm', -2 * torque, 2 * torque, torque * 1.001, f'servo limit {torque:.2f} Nm', 1),
            sf.Graph((x0, 816, x1, 1074), 'Left knee: speed', t, np.abs(jump.speed[:n]), 'rad/s', 0, round(max(10, speed * 1.6)), speed, f'servo top speed {speed:.1f} rad/s', 1)], n


def times(jump, slow=.1, before=.12, after=.12):
    """Moments of the pictures: real speed, slow through the flight, real speed again. Yields (seconds, is it slow)."""
    t = SETTLE - .25
    end = min(jump.landing + .8, jump.t[-1])
    while t < end:
        is_slow = jump.takeoff - before < t < jump.landing + after
        yield t, is_slow
        t += (slow if is_slow else 1) / sf.FPS


def show(jump, words, tags, view=(.78, 97, -5), top_mm=60, slow=.1, **kw):
    scene = stage()
    panel, n = graphs(jump, top_mm, **kw)
    image = None
    for t, is_slow in times(jump, slow):
        i = min(jump.at(t), n - 1)
        now = words[0] if t < jump.takeoff else words[1] if t < jump.landing else words[2]
        lean = jump.q[i]
        cam = sf.camera([.5 * lean[0], .5 * lean[1], max(.15, .8 * lean[2])], *view)
        chips = [(f't = {t:.2f} s', sf.INK)] + ([(f'{1 / slow:.0f} times slower', sf.AMBER)] if is_slow else [])
        if t >= jump.landing + .3:
            chips.append(tags)
        image = sf.with_panel(scene.shot(jump.q[i], cam, (1280, 1080)), panel, i, *now, chips)
        yield image
    yield from sf.hold(image, 1.8)


def part_title():
    j = Jump(f'Listed servo | {STAND}')
    scene = stage(False)
    top = int(np.argmax(j.low * (j.t > SETTLE)))
    picture = scene.shot(j.q[top], sf.camera([0, 0, .09], .95, 118, -4))
    a, b = row('Listed servo', STAND), row('Listed servo', ANY)
    yield from sf.title(picture, 'How high can AiNex jump?', 'Hiwonder AiNex, 2.35 kg, with its own servos, in simulation.',
                        [(f'{height(a):.0f} mm, landing on its feet in {a["stands_after"]} of {a["trials"]} trials.', sf.GREEN),
                         ('Letting it fall did not get it any higher.' if height(b) <= height(a) else f'{height(b):.0f} mm if it is allowed to fall.', sf.AMBER)])


def part_steps():
    tried = sum(r['jumps_tried'] for r in ROWS)
    yield from sf.steps('How the test works', [
        ('Move', 'Crouch, push, pull the legs up, land', 'both legs do the same, the arms swing'),
        ('Limit', 'The servo gives what its data sheet says', f'{TORQUE} Nm standing still, nothing at {SPEED:.1f} rad/s'),
        ('Search', 'The computer tries different jumps and keeps the best', f'{tried:,} jumps for all servos'),
        ('Score', 'Height of the lowest point of the feet', 'the body must be within 45° of upright'),
        ('Repeat', 'The best jump is done 100 times', 'mass, grip, strength and start differ a little')],
        'Height is measured from the floor to the lowest point of either foot.',
        'Every height is the middle of 100 trials.')


def part_stand():
    j, a = Jump(f'Listed servo | {STAND}'), row('Listed servo', STAND)
    yield from show(j, [('Crouch, then push as hard as the servos can', 'The knee reaches the top speed of its servo. That, not strength, is what holds it back.'),
                        (f'{j.low[j.at(j.takeoff):j.at(j.landing)].max():.0f} mm off the floor', 'It gains height mostly by pulling its legs up.'),
                        ('Lands on both feet and stays standing', f'{a["stands_after"]} of {a["trials"]} trials ended standing.')], ('LANDED', sf.GREEN))


def part_strong():
    a, own, b = row('Twice both', STAND), row('Listed servo', STAND), row('Twice both', ANY)
    j = Jump(f'Twice both | {STAND}', 2 * TORQUE, 2 * SPEED)
    yield from show(j, [('Now with servos twice as strong and twice as fast', 'Everything else is the same robot.'),
                        (f'{j.low[j.at(j.takeoff):j.at(j.landing)].max():.0f} mm off the floor', f'With its own servos it was {height(own):.0f} mm.'),
                        ('Lands on both feet and stays standing', f'{a["stands_after"]} of 100 stood. If it may fall, this robot reaches {height(b):.0f} mm.')],
                    ('LANDED', sf.GREEN), top_mm=100, torque=2 * TORQUE, speed=2 * SPEED)


def part_servos():
    names = ['Listed servo', 'Twice the torque', 'Twice the speed', 'Twice both']
    values = [height(row(n, STAND)) for n in names]
    best = max(values)
    yield from sf.bars('What would make it jump higher?', 'height of the feet in mm, landing on its feet, for four leg servos', values, names, 'mm',
                       f'Twice the torque and twice the speed: {best:.0f} mm instead of {values[0]:.0f} mm', math.ceil(best / 20 + .3) * 20, 6.5,
                       [sf.GREEN, sf.BLUE, sf.BLUE, sf.BLUE], 0)


def part_results():
    out = []
    for name, label in (('Listed servo', 'Its own servos'), ('Listed servo, inertia 0.004', 'Own servos, light gears (0.004 kg·m²)'),
                        ('Listed servo, inertia 0.1', 'Own servos, heavy gears (0.1 kg·m²)'), ('Twice both', 'Twice the torque and speed')):
        a, b = row(name, STAND), row(name, ANY)
        out += [(f'{label}: landing on its feet', f'{height(a):.0f} mm, {a["stands_after"]} of 100 stood', sf.GREEN if a['stands_after'] > 90 else sf.AMBER),
                (f'{label}: falling allowed', f'{height(b):.0f} mm', None)]
    yield from sf.results('Results: height of the feet', out, 8)


def part_limits():
    yield from sf.notes('Test conditions', [
        'MuJoCo simulation. 100 trials for every servo.',
        'Leg servo: 3.43 Nm and 5.2 rad/s, the values Hiwonder lists.',
        'Servo gear inertia: 0.004, 0.01 and 0.1 kg·m², because it sets the jump height.',
        'Weight, servo force, floor grip and starting pose change a little in every trial.'],
        ['Robot shapes from Hiwonder. Physics by MuJoCo.', 'Simulation study by ISSR Labs. issr.co.in'])


if __name__ == '__main__':
    sf.main(['title', 'steps', 'stand', 'strong', 'servos', 'results', 'limits'], globals(), ('stand', 'strong'))
