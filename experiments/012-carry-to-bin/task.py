# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Carry to bin: pick a block at the table, walk to a yellow bin found with the head camera, drop the block in."""
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from issr_ainex.arms import YELLOW, Hands, hand_model  # noqa: E402
from issr_ainex.policy import LEGS, STANCE  # noqa: E402
from issr_ainex.robot import SimRobot  # noqa: E402

SCENE = ROOT / 'model' / 'scenes' / 'hands_bin.xml'
TABLE, RIM = 0.125, 0.090
AREA = ((.105, .125), (-.070, -.040))
DROP = np.array([.145, -.055])  # where the bin should be, seen from the body, when the hand lets go
REACH = ((.105, .150), (-.12, -.01))


def new_robot():
    robot = SimRobot(model=hand_model(SCENE))
    for size in ((640, 480), (320, 240)):  # the first picture of each size is slow; take it before the clock runs
        robot.camera(width=size[0], height=size[1])
    return robot


def setup(robot, x, y, turn, bin_at, bin_turn=0.0):
    m, d = robot.model, robot.data
    robot.reset()
    at = m.joint('block_red').qposadr[0]
    d.qpos[at:at + 7] = [x, y, TABLE + .0151, math.cos(turn / 2), 0, 0, math.sin(turn / 2)]
    d.mocap_pos[0] = [*bin_at, 0]
    d.mocap_quat[0] = [math.cos(bin_turn / 2), 0, 0, math.sin(bin_turn / 2)]
    mujoco.mj_forward(m, d)
    hands = Hands(robot, TABLE)
    hands.rest('r', .3)
    hands.rest('l', .3)
    hands.look_down()
    robot.advance(.7)
    return hands


def see_bin(hands):
    """Centre of the bin in the body frame, or None."""
    spot = hands.find(hands.robot.camera(width=320, height=240), RIM - TABLE, YELLOW, min_area=40, whole=True).get('yellow')
    return None if spot is None else np.array(spot[:2])


def turn_way(robot, side):
    robot.walk(0, 0, .5 * side)


def run_task(hands, side=1, say=lambda text: None, limit=60.0):
    """Camera, servos and IMU only. side: 1 to look for the bin to the left first, -1 to the right.

    Returns what the robot noticed: 'dropped', 'empty hand', 'bin not found' or 'time out'.
    """
    robot = hands.robot
    say('Pick up the block')
    for _ in range(3):
        robot.advance(.2)
        found = hands.find(robot.camera())
        if found and hands.pick('r', next(iter(found.values()))):
            break
        hands.rest('r', .8)
    else:
        return 'empty hand'
    side_pose, *_ = hands.solve('r', np.array([.07, -.15, hands.table + .11]))
    hands.move('r', [side_pose], 1.0)

    say('Step back from the table')
    robot.policy.reset()
    start = robot.yaw
    robot.walk(-.10, heading=start)
    robot.advance(2.5)
    robot.set_joints({'head_tilt': -.55})
    say('Look for the yellow bin')
    began, bin_at = robot.data.time, None
    while bin_at is None:
        turn_way(robot, side)
        robot.advance(.2)
        bin_at = see_bin(hands)
        if robot.data.time - began > 25 or robot.fallen:
            return 'bin not found'
    say('Walk to the bin')
    lost, near = 0, 0
    while robot.data.time - began < limit and not robot.fallen:
        seen = see_bin(hands)
        if seen is None:
            lost += 1
            if lost > 10:
                return 'bin not found'
        else:
            lost, bin_at = 0, seen
        robot.set_joints({'head_tilt': -.55 if bin_at[0] > .32 else -.95})
        ahead = bin_at[0] - DROP[0]
        bearing = math.atan2(bin_at[1] - DROP[1], max(bin_at[0], .12))
        inside = abs(ahead) < .013 and abs(bin_at[1] - DROP[1]) < .035
        near = near + 1 if inside else 0
        if inside:
            robot.walk(0, 0, 0)
            if near >= 5:
                break
        else:
            speed = float(np.clip(1.2 * ahead, -.06, .15))
            if abs(speed) < .04:
                speed = math.copysign(.04, speed)
            if abs(bearing) > .5:
                speed = 0
            robot.walk(speed, 0, float(np.clip(1.5 * bearing, -.5, .5)))
        robot.advance(.2)
    else:
        return 'time out'
    say('Drop it in')
    robot.set_joints(dict(zip(LEGS, STANCE)))
    robot.advance(.4)
    seen = see_bin(hands)
    target = bin_at if seen is None else seen
    target = np.array([np.clip(v, *r) for v, r in zip(target, REACH)])
    above = np.array([*target, hands.table + RIM - TABLE + .060])
    hands.move('r', [hands.solve('r', above)[0]], 1.2)
    robot.advance(.2)
    hands.gripper('r', .75)
    robot.advance(.5)
    hands.move('r', [side_pose], .8)
    return 'dropped'


def score(robot):
    """True position of the block, used for scoring only."""
    if robot.fallen:
        return 'robot fell'
    d = robot.data
    local = d.body('bin').xmat.reshape(3, 3).T @ (d.body('block_red').xpos - d.body('bin').xpos)
    if abs(local[0]) < .043 and abs(local[1]) < .043 and local[2] < .06:
        return 'in the bin'
    if d.body('block_red').xpos[2] > TABLE:
        return 'still on the table' if abs(d.body('block_red').xpos[1]) < .24 and d.body('block_red').xpos[0] > .085 else 'still in the hand'
    return 'on the floor'
