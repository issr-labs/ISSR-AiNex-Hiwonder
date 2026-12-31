# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Colour tracking, filmed or live.

    python experiments/007-colour-tracking/demo.py           # writes clip.mp4
    python experiments/007-colour-tracking/demo.py --live    # MuJoCo viewer
    python experiments/007-colour-tracking/demo.py --dark    # writes clip-dark.mp4: lost in low light
    python experiments/007-colour-tracking/demo.py --fast    # writes clip-fast.mp4: lost when the body turns too slowly
"""
import math
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from run import AZIMUTH, follow_body, make, place  # noqa: E402
from issr_ainex.film import Film, follow_camera, live  # noqa: E402
from issr_ainex.vision import HZ, HeadTracker, draw_blob  # noqa: E402


def follow(robot, path, seconds, body=False, after=None):
    """Track the ball while path(t) gives its angle and height."""
    tracker, start = HeadTracker(robot), robot.data.time
    tick = robot.on_step

    def step(r):
        place(r, *path(r.data.time - start))
        if tick:
            tick(r)
    robot.on_step = step
    for _ in range(round(seconds * HZ)):
        tracker.update()
        if body:
            follow_body(robot)
        robot.advance(1 / HZ)
    robot.on_step = tick


def swing(peak):
    amplitude = math.radians(40)
    omega = math.radians(peak) / amplitude
    return lambda t: (amplitude * math.sin(omega * t), .33 + .08 * math.sin(.7 * omega * t))


def script(robot, say=print):
    place(robot, 0)
    say('Head follows the red ball: 40 degrees per second')
    follow(robot, swing(40), 9.4)  # one and a half swings: ends in the middle
    say('120 degrees per second')
    follow(robot, swing(120), 6.3)
    say('Ball circles at 20 degrees per second: the body turns too')
    follow(robot, lambda t: (math.radians(20) * t, .33), 14, body=True)
    robot.stop()


def dim(robot, say=print):
    """The ball is lost when the picture gets too dark for the colour threshold."""
    m = robot.model
    full = m.vis.headlight.diffuse.copy(), m.vis.headlight.ambient.copy(), m.light_diffuse.copy()
    for level, text in ((1, 'Full light: ball tracked'), (.2, '20% light: ball tracked'),
                        (.05, '5% light, ball lost: the red is too dark for the colour threshold')):
        m.vis.headlight.diffuse[:], m.vis.headlight.ambient[:], m.light_diffuse[:] = (v * level for v in full)
        say(text)
        follow(robot, swing(40), 6.3)  # one swing: ends in the middle


def outrun(robot, say=print):
    """The ball circles faster than the body turns."""
    place(robot, 0)
    say('Ball circles at 30 degrees per second')
    follow(robot, lambda t: (math.radians(30) * t, .33), 9, body=True)
    say('Ball lost: the body turns at 17 degrees per second, the neck stops at 90')
    follow(robot, lambda t: (math.radians(30) * (t + 9), .33), 5, body=True)
    robot.stop()


FILMS = {'--dark': ('clip-dark.mp4', dim), '--fast': ('clip-fast.mp4', outrun)}

if __name__ == '__main__':
    os.environ.setdefault('AINEX_ARENA', '1')  # films and live windows in the ISSR arena
    robot = make()
    name, play = next((FILMS[a] for a in sys.argv if a in FILMS), ('clip.mp4', script))
    if '--live' in sys.argv:
        live(robot, play)
    else:
        camera = follow_camera(robot, 1.75, AZIMUTH, -14)
        camera.lookat[:] = .3, 0, .22
        with Film(HERE / name, robot, camera=camera, head_view=True) as film:
            film.overlay = lambda image: draw_blob(image, 'red')
            play(robot, lambda text: setattr(film, 'caption', text))
