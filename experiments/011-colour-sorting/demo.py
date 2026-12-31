# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Colour sorting, as a film or live.

    python experiments/011-colour-sorting/demo.py            # writes clip.mp4
    python experiments/011-colour-sorting/demo.py --live     # runs in the MuJoCo viewer
"""
import argparse
import math
import os
from pathlib import Path

import mujoco
from task import new_robot, serve, setup, sort_one

from issr_ainex import film as filming

HERE = Path(__file__).resolve().parent
LOGO_AT = (-.46, -.80)  # one ISSR wordmark on the floor, clear of the table
BLOCKS = [('blue', .112, -.055, 6), ('red', .118, -.050, -4), ('green', .114, -.058, 10)]


def camera():
    cam = mujoco.MjvCamera()
    cam.lookat[:] = .05, -.04, .17
    cam.distance, cam.azimuth, cam.elevation = .85, 200, -28
    return cam


def show(robot, say, on_ready=lambda hands: None):
    hands = setup(robot)
    on_ready(hands)
    for colour, x, y, turn in BLOCKS:
        serve(robot, colour, x, y, math.radians(turn))
        sort_one(hands, say=say)
    say('Three blocks, three trays')
    robot.advance(1.5)


if __name__ == '__main__':
    os.environ.setdefault('AINEX_ARENA', '1')  # films and live windows in the ISSR arena
    parser = argparse.ArgumentParser()
    parser.add_argument('--live', action='store_true')
    args = parser.parse_args()
    robot = new_robot()
    seen = {'draw': lambda image: image}

    def ready(hands):
        seen['draw'] = hands.draw

    def overlay(image):
        return seen['draw'](image)

    if args.live:
        filming.live(robot, lambda r: show(r, filming.say, ready), camera=camera(), follow=False, head_view=True,
                     overlay=overlay, logo_at=LOGO_AT)
    else:
        with filming.Film(HERE / 'clip.mp4', robot, camera=camera(), head_view=True, logo_at=LOGO_AT) as film:
            film.overlay = overlay
            show(robot, lambda text: setattr(film, 'caption', text), ready)
