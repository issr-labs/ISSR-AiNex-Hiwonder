# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""The pick and place task: one block, one tray, the right hand."""
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from issr_ainex.arms import Hands, hand_model  # noqa: E402
from issr_ainex.robot import SimRobot  # noqa: E402

SCENE = ROOT / 'model' / 'scenes' / 'hands_table.xml'
TABLE = 0.125
TRAY = np.array([0.115, -0.133])
RGBA = {'red': (.80, .10, .10, 1), 'green': (.10, .55, .18, 1), 'blue': (.08, .22, .75, 1)}
AREA = ((.105, .125), (-.070, -.040))  # x and y of the block, metres


def new_robot():
    robot = SimRobot(model=hand_model(SCENE))
    for size in ((640, 480), (320, 240)):  # the first picture of each size is slow; take it before the clock runs
        robot.camera(width=size[0], height=size[1])
    return robot


def setup(robot, x, y, yaw=0.0, colour='red', mass=.020, friction=.8):
    m, d = robot.model, robot.data
    geom, body = m.geom('block_red').id, m.body('block_red').id
    m.geom_rgba[geom] = RGBA[colour]
    m.geom_friction[geom, 0] = friction
    m.body_mass[body] = mass
    m.body_inertia[body] = mass * .03 ** 2 / 6
    mujoco.mj_setConst(m, d)
    robot.reset()
    at = m.joint('block_red').qposadr[0]
    d.qpos[at:at + 7] = [x, y, TABLE + .0151, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
    mujoco.mj_forward(m, d)
    hands = Hands(robot, TABLE)
    hands.rest('r', .3)
    hands.rest('l', .3)
    hands.look_down()
    robot.advance(.7)
    return hands


def run_task(hands, tries=3, say=lambda text: None):
    """Everything here uses the camera and the servos only. Returns what the robot itself noticed."""
    robot, log = hands.robot, []
    for n in range(tries):
        say('Look for the block')
        robot.advance(.2)
        found = {c: p for c, p in hands.find(robot.camera()).items() if p[1] > -.09}  # not on the tray
        if not found:
            log.append('not seen')
            continue
        colour, spot = next(iter(found.items()))
        say(f'{colour.capitalize()} block found: grip and lift')
        if hands.pick('r', spot):
            say('Place it on the tray')
            hands.place('r', TRAY)
            log.append('placed')
        else:
            log.append('empty hand')
        hands.rest('r', .8)
        if log[-1] == 'placed':
            break
    return log


def score(robot):
    """True position of the block, used for scoring only."""
    p = robot.data.body('block_red').xpos
    if robot.fallen:
        return 'robot fell'
    off = np.abs(p[:2] - TRAY)
    if off[0] < .032 and off[1] < .034 and abs(p[2] - TABLE - .017) < .006:
        return 'on tray'
    if p[2] > TABLE + .04 or (p[0] < .08 and p[2] > .05):
        return 'still in the hand'
    if p[2] < TABLE - .02:
        return 'fell off the table'
    if off[0] < .049 and off[1] < .051:
        return 'on the rim of the tray'
    return 'left on the table'
