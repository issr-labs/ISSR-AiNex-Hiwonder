# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Colour sorting: blocks arrive one at a time, the camera names the colour, the right hand puts each on its tray."""
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from issr_ainex.arms import Hands, hand_model  # noqa: E402
from issr_ainex.robot import SimRobot  # noqa: E402

SCENE = ROOT / 'model' / 'scenes' / 'hands_sorting.xml'
TABLE = 0.125
TRAYS = {'red': (.115, -.168), 'green': (.118, .006), 'blue': (.115, -.117)}
AREA = ((.105, .125), (-.065, -.045))  # where a person puts the next block


def new_robot():
    robot = SimRobot(model=hand_model(SCENE))
    for size in ((640, 480), (320, 240)):  # the first picture of each size is slow; take it before the clock runs
        robot.camera(width=size[0], height=size[1])
    return robot


def setup(robot):
    robot.reset()
    hands = Hands(robot, TABLE)
    hands.rest('r', .3)
    hands.rest('l', .3)
    hands.look_down()
    robot.advance(.7)
    return hands


def serve(robot, colour, x, y, turn):
    """Put the next block on the table, 5 mm above it."""
    m, d = robot.model, robot.data
    joint = m.joint(f'block_{colour}')
    at, v = joint.qposadr[0], joint.dofadr[0]
    d.qpos[at:at + 7] = [x, y, TABLE + .020, math.cos(turn / 2), 0, 0, math.sin(turn / 2)]
    d.qvel[v:v + 6] = 0
    mujoco.mj_forward(m, d)
    robot.advance(.3)


def in_area(spot, margin=.012):
    return all(low - margin < v < high + margin for v, (low, high) in zip(spot, AREA))


def sort_one(hands, tries=3, say=lambda text: None):
    """Uses the camera and the servos only. Returns (colour it saw, number of tries, True if it let go over a tray)."""
    robot, colour = hands.robot, None
    for n in range(1, tries + 1):
        robot.advance(.2)
        found = {c: s for c, s in hands.find(robot.camera()).items() if in_area(s)}
        if not found:
            say('No block in front')
            continue
        colour, spot = next(iter(found.items()))
        say(f'Camera: {colour} block')
        held = hands.pick('r', spot)
        if held:
            say(f'{colour.capitalize()} tray')
            hands.place('r', TRAYS[colour])
        hands.rest('r', .8)
        if held:
            return colour, n, True
    return colour, tries, False


def where(robot, colour):
    """True place of a block, used for scoring only."""
    p = robot.data.body(f'block_{colour}').xpos
    if p[2] > TABLE + .04 or (p[0] < .08 and p[2] > .05):
        return 'still in the hand'
    if p[2] < TABLE - .02:
        return 'fell off the table'
    for name, (x, y) in TRAYS.items():
        if abs(p[0] - x) < .030 and abs(p[1] - y) < .024 and abs(p[2] - TABLE - .017) < .006:
            return f'{name} tray'
    return 'left on the table'
