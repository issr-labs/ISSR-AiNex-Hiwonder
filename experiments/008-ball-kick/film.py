# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""The study film of experiment 008, made from the runs kept by record.py.

    python experiments/008-ball-kick/film.py <folder of record.py> <out.mp4>          # all parts, three at a time
    python experiments/008-ball-kick/film.py <folder> <out.mp4> --still run 12        # one picture, 12 s into a part
"""
import itertools
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import run  # noqa: E402
from issr_ainex import study_film as sf  # noqa: E402
from issr_ainex.arena import arena_model  # noqa: E402
from issr_ainex.policy import LEGS  # noqa: E402
from issr_ainex.vision import SIZE, draw_blob  # noqa: E402

HERO = 4  # the trial shown in full
RATED = 3.43  # Nm, HX-35H servo at 11.1 V
SAY = {
    'Searching': ('Looking for the ball', 'It turns on the spot and looks far and near. The ball can be anywhere around it.'),
    'Walking': ('Walking to the ball', 'The head stays on the ball. The camera tells it how far, and to which side.'),
    'Stepping': ('Not lined up: stepping back to try again', 'The ball must be within 22 mm of the line of one foot.'),
    'Kicking': ('Weight on one leg, and kick', 'The kicking leg swings forward in 0.2 s.'),
}


class Trial:
    def __init__(self, folder, number, wide=False):
        z = np.load(Path(folder) / f'trial-{number:02d}{"-wide" if wide else ""}.npz')
        self.t, self.q, self.torque, self.seen = z['t'], z['qpos'], z['torque'], z['seen']
        self.events, self.row = json.loads(str(z['events'])), json.loads(str(z['row']))

    def phase(self, i):
        past = [text for when, text in self.events if when <= self.t[i]]
        return past[-1] if past else 'Searching'

    @property
    def kick(self):
        return next((int(np.searchsorted(self.t, when)) for when, text in self.events if text.startswith('Kicking')), None)


def head_picture(stage, q, size):
    """What the head camera shows, with the ball circled as the program finds it."""
    mujoco_camera = mujoco.MjvCamera()
    mujoco_camera.type, mujoco_camera.fixedcamid = mujoco.mjtCamera.mjCAMERA_FIXED, stage.model.camera('head_camera').id
    return Image.fromarray(draw_blob(np.array(stage.shot(q, mujoco_camera, size, shadows=False)), 'red'))


def stage_and_addresses():
    stage = sf.Replay(arena_model(run.SCENE))
    return stage, int(stage.model.joint('root').qposadr[0]), int(stage.model.joint('ball').qposadr[0])


def smooth(path, seconds):
    n = int(seconds * 100)
    kernel = np.hanning(2 * n + 3)[1:-1]
    kernel /= kernel.sum()
    return np.column_stack([np.convolve(np.pad(c, n, mode='edge'), kernel, 'valid') for c in path.T])


def side_of(trial):
    return 'l' if 'left' in trial.phase(len(trial.t) - 1) else 'r'


def heading(q, root):
    w, x, y, z = q[root + 3:root + 7]
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


# parts of the film

def part_title(folder):
    hero = Trial(folder, HERO)
    stage, root, ball = stage_and_addresses()
    k, turn = hero.kick, math.degrees(heading(hero.q[hero.kick], stage_and_addresses()[1]))
    at = hero.q[k][root:root + 3]
    view = sf.camera([*at[:2], .10], 1.05, turn + 128, -9)
    swing = k + 80 + 118  # waiting 0.8 s, then 1.0 s of weight shift and lift, then the swing
    picture = stage.shot(hero.q[min(swing, len(hero.t) - 1)], view)
    rows = json.loads((HERE / 'results-arena.json').read_text())
    good = [r for r in rows if r['view_deg'] == 62]
    wide = [r for r in rows if r['view_deg'] == 120]
    yield from sf.title(
        picture, 'Can AiNex find a ball and kick it?', 'Using only the camera in its head. Hiwonder AiNex, in simulation.',
        [(f'Yes. It kicked the ball in {sum(r["kicked"] for r in good)} of {len(good)} trials and fell in {sum(r["fell"] for r in good)}.', sf.GREEN),
         ('With a wide angle lens it can lose the ball and never get there.', sf.RED)])


def part_steps(folder):
    yield from sf.steps(
        'How the test works',
        [('Place', 'A 50 mm ball is put anywhere around the robot', '0.4 to 1.5 m away, also behind it'),
         ('Look', 'The robot turns on the spot until it sees the ball', 'it is not told where the ball is'),
         ('Walk', 'It keeps its eyes on the ball and walks to it', 'distance worked out from the camera picture'),
         ('Line up', 'It stops with the ball in front of one foot', 'steps back and tries again if it is off'),
         ('Kick', 'One leg carries the weight, the other swings', 'then it must still be standing')],
        '20 trials, each with the ball in a different place.',
        'A kick counts if the ball rolls at least 0.3 m, forwards.')


def panel(trial, root, ball):
    q, t = trial.q, trial.t
    apart = np.hypot(q[:, ball] - q[:, root], q[:, ball + 1] - q[:, root + 1])
    x0, x1 = 1292, 1908
    side = side_of(trial)
    speed = np.r_[0, np.hypot(np.diff(q[:, ball]), np.diff(q[:, ball + 1])) * 100]
    speed = np.convolve(speed, np.ones(5) / 5, 'same')
    return [sf.Graph((x0, 494, x1, 682), 'Distance to the ball', t, apart, 'm', 0, 2, digits=2),
            sf.Graph((x0, 690, x1, 878), 'Kicking leg: hip motor', t, trial.torque[:, LEGS.index(f'{side}_hip_pitch')], 'Nm', -4, 4,
                     RATED, 'servo rating 3.43 Nm', 1),
            sf.Graph((x0, 886, x1, 1074), 'Speed of the ball', t, speed, 'm/s', 0, 1.5, digits=2)]


def run_frame(trial, stage, root, ball, graphs, i, view, words, under, extra):
    image = Image.new('RGB', (sf.W, sf.H), sf.BACK)
    image.paste(stage.shot(trial.q[i], view, (1280, 1080)), (0, 0))
    sf.stamp(image)
    image.paste(head_picture(stage, trial.q[i], (616, 462)), (1292, 12))
    draw = ImageDraw.Draw(image, 'RGBA')
    draw.rounded_rectangle((1304, 24, 1304 + 296, 70), 9, fill=(0, 0, 0, 200))
    sf.text(draw, (1318, 28), 'What the robot sees', 28, bold=True)
    for graph in graphs:
        graph.paste(image, i)
    sf.chips(image, [(f't = {trial.t[i]:.1f} s', sf.INK)] + extra, 1256)
    sf.caption(image, words, under)
    return image


def part_run(folder):
    trial = Trial(folder, HERO)
    stage, root, ball = stage_and_addresses()
    graphs = panel(trial, root, ball)
    q, k = trial.q, trial.kick
    middle = smooth(np.column_stack([.62 * q[:, root + j] + .38 * q[:, ball + j] for j in (0, 1)]), .8)
    apart = smooth(np.hypot(q[:, ball] - q[:, root], q[:, ball + 1] - q[:, root + 1])[:, None], .8)[:, 0]
    turn = math.degrees(heading(q[k], root)) + 140
    for i in range(0, k + 80, 4):  # real speed up to the kick
        words, under = SAY[trial.phase(i).split()[0]]
        view = sf.camera([*middle[i], .17], 1.05 + .62 * apart[i], turn + 8 * math.cos(i / 500), -15)
        yield run_frame(trial, stage, root, ball, graphs, i, view, words, under, [])
    close = turn - 140 + 100
    for i in range(k + 80, min(k + 80 + 260, len(q))):  # the kick from the side, at a quarter of the speed
        view = sf.camera([*(q[k][root:root + 2] + .10 * np.array([math.cos(math.radians(close - 100)), math.sin(math.radians(close - 100))])), .15],
                         .82, close, -7)
        yield run_frame(trial, stage, root, ball, graphs, i, view, *SAY['Kicking'], [('quarter speed', sf.AMBER)])
    last = len(q) - 1
    words = f'The ball rolled {trial.row["ball_travel_m"]:.2f} m and the robot is still standing'
    under = f'Found, reached and kicked {trial.row["time_s"]:.0f} s after the start.'
    for i in range(min(k + 340, last), last, 4):
        view = sf.camera([*middle[i], .17], 1.05 + .62 * apart[i], turn, -15)
        image = run_frame(trial, stage, root, ball, graphs, i, view, words, under, [('KICKED', sf.GREEN)])
        yield image
    yield from sf.hold(image, 1.6)


def part_grid(folder):
    trials = [Trial(folder, n) for n in range(20)]
    stage, root, ball = stage_and_addresses()
    wide, high, speed = 370, 212, 4
    size = (wide, 176)
    finals = {}
    longest = max(len(t.t) for t in trials)
    kicked = sum(t.row['kicked'] for t in trials)
    stage.model.mat('floor').reflectance = 0
    for f in itertools.count(0, 2):
        i = f * 4 * speed
        image = sf.sheet()
        draw = ImageDraw.Draw(image)
        sf.text(draw, (sf.W / 2, 62), 'The same test 20 times, the ball in a new place each time', 46, bold=True, anchor='mm')
        done = 0
        for n, trial in enumerate(trials):
            x, y = 15 + (n % 5) * (wide + 10), 124 + (n // 5) * (high + 6)
            over = i >= len(trial.t)
            if n not in finals:
                j = min(i, len(trial.t) - 1)
                q = trial.q[j]
                angle = math.radians(trial.row['ball_angle_deg'])
                look = [.5 * (q[root] + q[ball]), .5 * (q[root + 1] + q[ball + 1]), .14]
                gap = math.hypot(q[root] - q[ball], q[root + 1] - q[ball + 1])
                tile = stage.shot(q, sf.camera(look, .85 + .75 * gap, math.degrees(angle) + 140, -20), size)
                if over:
                    finals[n] = tile
            else:
                tile = finals[n]
            image.paste(tile, (x, y))
            good = trial.row['kicked']
            if over:
                done += 1
                draw.rectangle((x - 2, y - 2, x + wide + 1, y + size[1] + 1), outline=sf.GREEN if good else sf.RED, width=4)
            sf.text(draw, (x + 4, y + 178), f'trial {n + 1}', 22, sf.DIM)
            state = (f'KICKED, rolled {trial.row["ball_travel_m"]:.2f} m' if good else 'FAILED') if over else trial.phase(j).split()[0].lower().replace('searching', 'looking').replace('stepping', 'lining up again')
            sf.text(draw, (x + wide - 4, y + 178), state, 22, (sf.GREEN if good else sf.RED) if over else sf.INK, bold=over, anchor='ra')
        words = f'{kicked} of 20 kicked, 0 falls' if done == 20 and not any(t.row['fell'] for t in trials) else f'{done} of 20 done'
        sf.text(draw, (sf.W / 2, 1030), words, 42, sf.GREEN if done == 20 else sf.INK, bold=True, anchor='mm')
        sf.text(draw, (sf.W - 40, 1030), f'{speed} times speed', 26, sf.AMBER, anchor='rm')
        yield image
        yield image
        if i > longest:
            break
    yield from sf.hold(image, 2.5)


def part_bars(folder):
    rows = sorted((Trial(folder, n).row for n in range(20)), key=lambda r: r['ball_distance_m'])
    travel = [r['ball_travel_m'] for r in rows]
    off = max(abs(r['kick_direction_deg']) for r in rows)
    yield from sf.bars('How far did the ball roll?', 'metres, one bar for each trial, nearest starting ball on the left', travel,
                       [f'{r["ball_distance_m"]:.1f} m' for r in rows], 'm',
                       f'{min(travel):.2f} to {max(travel):.2f} m, always within {off}° of straight ahead', 3.0, 6.5)


def part_wide(folder):
    normal, wide = Trial(folder, 1), Trial(folder, 1, wide=True)
    stage, root, ball = stage_and_addresses()
    other, _, _ = stage_and_addresses()
    run.set_field_of_view(type('R', (), {'model': other.model})(), 120)
    speed, seconds = 4, 44
    angle = normal.row['ball_angle_deg'] + 140
    for f in range(0, round(seconds / speed * sf.FPS), 2):
        image = sf.sheet()
        draw = ImageDraw.Draw(image, 'RGBA')
        sf.text(draw, (sf.W / 2, 62), 'The same ball, seen through a wide angle lens', 46, bold=True, anchor='mm')
        for k, (trial, scene, name) in enumerate(((normal, stage, 'Normal lens, 62°'), (wide, other, 'Wide angle lens, 120°'))):
            x = 20 + k * 950
            i = min(f * 4 * speed, len(trial.t) - 1)
            q = trial.q[i]
            gap = math.hypot(q[root] - q[ball], q[root + 1] - q[ball + 1])
            look = [.5 * (q[root] + q[ball]), .5 * (q[root + 1] + q[ball + 1]), .14]
            image.paste(stage.shot(q, sf.camera(look, .85 + .7 * gap, angle, -17), (930, 430)), (x, 130))
            # the very picture the program works with, enlarged
            head = head_picture(scene, q, SIZE).resize((480, 360), Image.NEAREST)
            image.paste(head, (x + 450, 575))
            sf.text(draw, (x + 6, 585), name, 40, sf.BLUE, bold=True)
            sf.text(draw, (x + 6, 645), 'What it sees, enlarged:', 28, sf.INK)
            sf.text(draw, (x + 6, 682), '160 by 120 points', 28, sf.DIM)
            seen = f'{100 * np.mean(~np.isnan(trial.seen[:i + 1, 0])):.0f}%'
            sf.text(draw, (x + 6, 750), 'Ball in view so far', 28, sf.INK)
            sf.text(draw, (x + 6, 784), f'{seen} of the time', 40, sf.INK, bold=True)
            if k == 0 and i == len(trial.t) - 1:
                sf.text(draw, (x + 6, 868), 'KICKED', 48, sf.GREEN, bold=True)
            if k == 1 and f > (seconds / speed - 4) * sf.FPS:
                sf.text(draw, (x + 6, 858), 'FAILED', 48, sf.RED, bold=True)
        if f > (seconds / speed - 4) * sf.FPS:
            sf.text(draw, (sf.W / 2, 990), 'Through the wide lens this ball is only 2 to 3 points wide, so the robot keeps losing it', 38, sf.RED, bold=True, anchor='mm')
            sf.text(draw, (sf.W / 2, 1042), 'It never reached this ball in 90 s. The first 44 s are shown.', 27, sf.DIM, anchor='mm')
        sf.text(draw, (sf.W - 30, 62), f'{speed} times speed', 26, sf.AMBER, anchor='rm')
        yield image
        yield image
    yield from sf.hold(image, 2.0)


def part_results(folder):
    rows = json.loads((HERE / 'results-arena.json').read_text())
    a, b = [r for r in rows if r['view_deg'] == 62], [r for r in rows if r['view_deg'] == 120]
    of = lambda rows, key: f'{sum(r[key] for r in rows)} of {len(rows)}'
    yield from sf.results('Results', [
        ('Ball found', of(a, 'found'), sf.GREEN), ('Ball reached', of(a, 'reached'), sf.GREEN), ('Ball kicked', of(a, 'kicked'), sf.GREEN),
        ('Falls', of(a, 'fell'), sf.GREEN),
        ('How far the ball rolled, average', f'{np.mean([r["ball_travel_m"] for r in a]):.2f} m', None),
        ('Time for the whole task, average', f'{np.mean([r["time_s"] for r in a]):.0f} s', None),
        ('Same with the wide angle lens, dark floor', of(b, 'kicked'), sf.AMBER),
        ('Same with the wide angle lens, pale floor', '2 of 5', sf.RED)])


def part_limits(folder):
    yield from sf.notes('Test conditions', [
        'MuJoCo simulation, flat floor, one red ball that lies still.',
        'The ball starts 0.4 to 1.5 m away, in any direction.',
        'The robot kicks straight ahead.',
        'Camera: 62° view, 160 by 120 points, compared with a 120° view.'],
        ['Walking controller from AiNexGym. Robot shapes from Hiwonder. Physics by MuJoCo.', 'Simulation study by ISSR Labs. issr.co.in'])


PARTS = ['title', 'steps', 'run', 'grid', 'bars', 'wide', 'results', 'limits']


def make(job):
    folder, part, path = job
    return part, sf.write(path, globals()[f'part_{part}'](folder)) / sf.FPS


if __name__ == '__main__':
    folder, out = sys.argv[1], Path(sys.argv[2])
    if '--still' in sys.argv:
        part, when = sys.argv[4], float(sys.argv[5])
        frame = None
        for n, image in enumerate(globals()[f'part_{part}'](folder)):
            frame = image
            if n >= when * sf.FPS:
                break
        frame.save(out)
    else:
        only = sys.argv[4].split(',') if '--only' in sys.argv else PARTS
        paths = {p: out.with_name(f'{out.stem}-{p}.mp4') for p in PARTS}
        with ProcessPoolExecutor(3) as pool:
            order = sorted(only, key=lambda p: ['grid', 'run', 'wide'].index(p) if p in ('grid', 'run', 'wide') else 9)
            for part, seconds in pool.map(make, [(folder, p, paths[p]) for p in order]):
                print(f'{part}: {seconds:.1f} s', flush=True)
        sf.join([paths[p] for p in PARTS], out)
