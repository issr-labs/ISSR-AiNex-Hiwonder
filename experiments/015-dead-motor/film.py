# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""The study film of experiment 015. python experiments/015-dead-motor/film.py <out.mp4>"""
import json
import runpy
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1])]
from issr_ainex import SCENE, study_film as sf  # noqa: E402
from issr_ainex.arena import arena_model  # noqa: E402
from issr_ainex.robot import SimRobot  # noqa: E402

RUN = runpy.run_path(str(HERE / 'run.py'), run_name='dead_motor')
ROWS = json.loads((HERE / 'results.json').read_text())
NAMES = {'hip_yaw': 'Hip turn', 'hip_roll': 'Hip sideways', 'hip_pitch': 'Hip forward', 'knee': 'Knee',
         'ank_pitch': 'Ankle forward', 'ank_roll': 'Ankle sideways', 'none': 'No failure'}
JOINTS = [j for j in NAMES if j != 'none']


def falls(joint, how, then='walk on'):
    r = next(r for r in ROWS if (r['joint'], r['failure'], r['then']) == (joint, how, then))
    return r['falls'], r['trials']


def recorded(joint, how, then, number, seconds=5.0):
    """The same trial as in run.py, with its states kept. The failure comes 1 s after the first picture."""
    robot = SimRobot(model=arena_model(SCENE, azimuth=140))
    robot.model.vis.quality.shadowsize = 2048
    states = []
    robot.on_step = lambda r: states.append(r.data.qpos.copy())
    RUN['start'](number, robot)
    begin = max(0, len(states) - 100)
    if joint:
        RUN['fail'](robot, joint, how)
    fell = None
    for i in range(round(seconds * 100)):
        if i == 10 and then == 'stop':
            robot.stop()
        robot.step()
        if robot.fallen and fell is None:
            fell = (i + 1) / 100
        if fell and (i + 1) / 100 > fell + .6:
            break
    return robot, states[begin:], fell


def pictures(joint, how, then, number, size, seconds=5.0, every=8):
    """States every 0.08 s; the red part is the dead joint."""
    robot, states, fell = recorded(joint, how, then, number, seconds)
    return states[::every], fell


def red_leg(model, joint, on):
    """Colours the part that the dead servo should move."""
    body = model.joint(joint).bodyid[0]
    for g in range(model.ngeom):
        if model.geom_bodyid[g] == body and model.geom_group[g] == 2:
            if on:
                model.geom_matid[g], model.geom_rgba[g] = -1, (.95, .16, .14, 1)


def part_title():
    robot, states, fell = recorded('l_knee', 'limp', 'walk on', 0)
    scene = sf.Replay(robot.model)
    red_leg(robot.model, 'l_knee', True)
    q = states[100 + int((fell or 1) * 100 * .8)]
    picture = scene.shot(q, sf.camera([q[0], q[1], .10], .95, 128, -7))
    worst = max(JOINTS, key=lambda j: falls(j, 'limp')[0])
    safe = [NAMES[j].lower() for j in JOINTS if falls(j, 'limp')[0] == 0]
    f, n = falls(worst, 'limp')
    lines = [(f'{" or ".join(NAMES[j].lower() for j in JOINTS if falls(j, "limp")[0] == f)} motor dead: it fell in {f} of {n} trials each.'.capitalize(), sf.RED)]
    lines.append((f'{" or ".join(safe)} motor dead: no falls.'.capitalize(), sf.GREEN) if safe else
                 ('Every leg motor can bring it down.', sf.RED))
    yield from sf.title(picture, 'One leg motor dies while walking. Does it fall?', 'Hiwonder AiNex in simulation: 6 kinds of leg joint, two kinds of failure.', lines)


def part_steps():
    yield from sf.steps('How the test works', [
        ('Walk', 'The robot walks forward at 0.15 m/s', 'random floor grip and starting pose'),
        ('Fail', 'One leg servo stops working', 'limp: no force. Stuck: it does not move'),
        ('Walk on', 'In half the trials nobody notices', 'the walking controller goes on as before'),
        ('Stop', 'In the other half it is told to stand', '0.1 s after the failure'),
        ('Count', 'Did it fall in the next 5 s?', f'{falls("knee", "limp")[1]} trials for every joint and failure')],
        'A fall: the body leans more than 45° or drops below 13 cm.', 'The walking controller learned to walk with 12 working motors.')


def grid(how, then, heading):
    size = (613, 376)
    sets = []
    for joint in JOINTS:
        robot, states, fell = recorded(f'l_{joint}', how, then, 1)
        scene = sf.Replay(robot.model)
        robot.model.mat('floor').reflectance = 0
        sets.append((joint, robot.model, scene, states, fell))
    dead = False
    for f in range(0, int(6.0 * sf.FPS), 2):
        i = f * 4
        if i >= 100 and not dead:
            dead = True
            for joint, model, *_ in sets:
                red_leg(model, f'l_{joint}', True)
        tiles = []
        for joint, model, scene, states, fell in sets:
            q = states[min(i, len(states) - 1)]
            picture = scene.shot(q, sf.camera([q[0], q[1], .13], 1.05, 140, -12), size, shadows=False)
            n, of = falls(joint, how, then)
            over = i > 500 or (fell and i > 100 + fell * 100)
            state = f'fell in {n} of {of}' if over else ('' if i < 100 else 'motor dead')
            tiles.append((picture, NAMES[joint], state, (sf.RED if n > of / 2 else sf.AMBER if n else sf.GREEN) if over else None))
        image = sf.mosaic(heading, tiles, 3, foot='Walking normally' if i < 100 else f'{(i - 100) / 100:.1f} s after the motor died. The part it should move is red.')
        yield image
        yield image
    yield from sf.hold(image, 2.5)


def part_limp():
    yield from grid('limp', 'walk on', 'The motor gives no force, and the robot walks on')


def part_stuck():
    yield from grid('stuck', 'walk on', 'The joint is stuck, and the robot walks on')


def part_bars():
    values, names, colours = [], [], []
    for j in JOINTS:
        for then, label in (('walk on', 'walks on'), ('stop', 'stops')):
            f, n = falls(j, 'limp', then)
            values.append(100 * f / n)
            names.append(NAMES[j] if then == 'walk on' else label)
            colours.append(sf.RED if then == 'walk on' else sf.BLUE)
    a = sum(falls(j, 'limp')[0] for j in JOINTS), sum(falls(j, 'limp')[1] for j in JOINTS)
    b = sum(falls(j, 'limp', 'stop')[0] for j in JOINTS)
    frames = sf.bars('Does it help to stop at once?', 'falls in per cent of the trials, motor without force. Red: it walks on. Blue: it stops 0.1 s later.', values, names, '%',
                     f'Walking on: {a[0]} falls in {a[1]} trials. Stopping at once: {b}.', 100, 7, colours, 0)
    yield from frames


def part_results():
    rows = [('No failure', f'{falls("none", "none")[0]} falls in {falls("none", "none")[1]}', sf.GREEN)]
    for j in JOINTS:
        a, b = falls(j, 'limp'), falls(j, 'stuck')
        rows.append((NAMES[j], f'no force: {a[0]} of {a[1]} fell.   Stuck: {b[0]} of {b[1]} fell.',
                     sf.GREEN if a[0] + b[0] == 0 else sf.RED if max(a[0], b[0]) > a[1] / 2 else sf.AMBER))
    yield from sf.results('Results when the robot walks on', rows, 8)


def part_limits():
    yield from sf.notes('Test conditions', [
        'MuJoCo simulation, flat floor, walking at 0.15 m/s.',
        'Limp: the servo gives no force. Stuck: the joint stays where it is.',
        '20 trials for every joint and failure, half with the left and half with the right leg.',
        'The walking controller learned to walk with 12 working motors.'],
        ['Walking controller from AiNexGym. Robot shapes from Hiwonder. Physics by MuJoCo.', 'Simulation study by ISSR Labs. issr.co.in'])


if __name__ == '__main__':
    sf.main(['title', 'steps', 'limp', 'stuck', 'bars', 'results', 'limits'], globals(), ('limp', 'stuck'))
