# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Pick and place, as a film or live.

    python experiments/010-pick-and-place/demo.py            # writes clip.mp4
    python experiments/010-pick-and-place/demo.py --live     # runs in the MuJoCo viewer
"""
import argparse
import math
import os
from pathlib import Path

import mujoco
from task import new_robot, run_task, setup

from issr_ainex import film as filming

HERE = Path(__file__).resolve().parent
LOGO_AT = (-.38, -.93)  # one ISSR wordmark on the floor, clear of the table
RUNS = [(.112, -.060, 8, 'red'), (.120, -.046, 12, 'green'), (.108, -.052, -8, 'blue')]


def camera():
    cam = mujoco.MjvCamera()
    cam.lookat[:] = .05, -.02, .17
    cam.distance, cam.azimuth, cam.elevation = .85, 215, -26
    return cam


def show(robot, say, on_ready=lambda hands: None):
    for x, y, turn, colour in RUNS:
        hands = setup(robot, x, y, math.radians(turn), colour)
        on_ready(hands)
        run_task(hands, say=say)
        robot.advance(.6)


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
