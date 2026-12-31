# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Carry to bin, as a film or live.

    python experiments/012-carry-to-bin/demo.py            # writes clip.mp4
    python experiments/012-carry-to-bin/demo.py --live     # runs in the MuJoCo viewer
"""
import argparse
import math
import os
from pathlib import Path

from task import new_robot, run_task, setup

from issr_ainex import film as filming

HERE = Path(__file__).resolve().parent
LOGO_AT = (-.38, -.85)  # one ISSR wordmark on the floor, clear of the table
BLOCK, BIN = (.115, -.055, math.radians(6)), (-.20, .60)


def camera(robot):
    return filming.follow_camera(robot, distance=1.25, azimuth=215, elevation=-22)


def show(robot, say, on_ready=lambda hands: None):
    hands = setup(robot, *BLOCK, BIN)
    on_ready(hands)
    run_task(hands, side=1, say=say)
    say('Done')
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
        filming.live(robot, lambda r: show(r, filming.say, ready), camera=camera(robot), follow=True, head_view=True,
                     overlay=overlay, logo_at=LOGO_AT)
    else:
        with filming.Film(HERE / 'clip.mp4', robot, camera=camera(robot), head_view=True, logo_at=LOGO_AT) as film:
            film.overlay, film.follow = overlay, True
            show(robot, lambda text: setattr(film, 'caption', text), ready)
