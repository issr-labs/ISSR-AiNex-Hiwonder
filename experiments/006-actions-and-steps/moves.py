# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Actions as keyframes (seconds, joint angles), and the step and hurdle walks."""
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from issr_ainex import SCENE  # noqa: E402
from issr_ainex.gait import HIP_X, HIP_Y, HIP_Z, STRAIGHT, Stepper, both_feet  # noqa: E402
from issr_ainex.arena import compiled  # noqa: E402
from issr_ainex.robot import SimRobot  # noqa: E402

ARMS = dict(l_sho_pitch=0, r_sho_pitch=0, l_sho_roll=-1.4, r_sho_roll=1.4, l_el_pitch=0, r_el_pitch=0,
            l_el_yaw=0, r_el_yaw=0, head_pan=0, head_tilt=0)

ARMS_OUT = ARMS | dict(l_sho_roll=-0.3, r_sho_roll=0.3)


def legs(drop=0.03, lean=0.0, ahead=0.0, left=0.0):
    """Both feet flat; the hips drop, lean, and move ahead or to the left (m, rad)."""
    z = HIP_Z - STRAIGHT + drop
    return both_feet((HIP_X - ahead, HIP_Y + 0.008 - left, z, 0), (HIP_X - ahead, -HIP_Y - 0.008 - left, z, 0), lean)


REST = ARMS | legs()
UP = dict(r_sho_roll=-0.9, r_el_yaw=0.5)
ACTIONS = {
    'wave': [(1.2, UP)] + [(0.4, dict(r_el_yaw=a, r_sho_roll=b)) for a, b in ((1.1, -0.8), (0.1, -1.0)) * 3] + [(1.2, REST)],
    'bow': [(1.5, legs(0.03, lean=0.5, ahead=-0.03) | dict(head_tilt=0.3)), (1.0, {}), (1.5, REST)],
    'squat': [(1.5, legs(0.085)), (0.7, {}), (1.5, REST)] * 2,
    'dance': [(0.8, legs(0.045))]
    + [k for _ in range(2) for k in (
        (0.7, legs(0.03, left=0.022) | dict(l_sho_roll=0.9, r_sho_roll=1.0, head_pan=0.5)),
        (0.7, legs(0.05) | dict(l_sho_roll=0, r_sho_roll=0, head_pan=0)),
        (0.7, legs(0.03, left=-0.022) | dict(l_sho_roll=-1.0, r_sho_roll=-0.9, head_pan=-0.5)),
        (0.7, legs(0.05) | dict(l_sho_roll=0, r_sho_roll=0, head_pan=0)))]
    + [(0.5, dict(l_sho_roll=0.9, r_sho_roll=-0.9)), (0.5, dict(l_sho_roll=0.2, r_sho_roll=-0.2))] * 2
    + [(1.0, REST)],
}


def play(robot, keyframes):
    """Move through the keyframes with a smooth start and stop at each."""
    goal = dict(robot.goal)
    for seconds, angles in keyframes:
        start, n = dict(goal), round(seconds * 100)
        for i in range(1, n + 1):
            u = i / n
            u = u * u * (3 - 2 * u)
            robot.set_joints({j: start[j] + u * (a - start[j]) for j, a in angles.items()})
            robot.step()
        goal.update(angles)


def obstacle_robot(kind=None, height=0.0):
    """The robot in front of a platform ('step') or a bar 10 mm deep ('hurdle'). The front face is 0.12 m ahead."""
    spec = mujoco.MjSpec.from_file(str(SCENE))
    if kind and height:
        half = 0.25 if kind == 'step' else 0.005
        spec.worldbody.add_geom(name='obstacle', type=mujoco.mjtGeom.mjGEOM_BOX, size=[half, 0.25, height / 2],
                                pos=[0.12 + half, 0, height / 2], rgba=[0.95, 0.55, 0.15, 1], contype=1, conaffinity=1,
                                friction=[1, 0.005, 0.0001])
    return SimRobot(model=compiled(spec))


AHEAD = 0.045           # m the hips move ahead of the standing foot for the first long step
NEAR = 0.018            # ankle position with the toes 5 mm before the obstacle
# far: ankle position with the heel past the edge. behind: hips behind the standing foot for the second long step.
# sway: hips over the standing foot, sideways. drop: hips below straight legs.
SETTINGS = {'step': dict(far=0.172, behind=-0.030, sway=0.028, drop=0.068),
            'hurdle': dict(far=0.186, behind=-0.040, sway=0.034, drop=0.062)}


def feet_across(robot, kind, height, lift=0.018, pace=1.0):
    """Two short steps up to the obstacle, then one foot after the other over the bar or onto the platform."""
    far, behind, sway, drop = (SETTINGS[kind][k] for k in ('far', 'behind', 'sway', 'drop'))
    s = Stepper(robot, drop=drop, spread=0.002)
    y = s.feet['l'][1]
    play(robot, [(1.0, s.angles() | ARMS_OUT)])   # the hands would touch the obstacle at the sides
    ground = height if kind == 'step' else 0.0
    clear = lift if kind == 'step' else height + lift

    def over(foot, shift, z=0.0):
        """Stand on one foot: hips over it, moved ahead or back by shift."""
        s.move(1.0 * pace, body=(s.feet[foot][0] + shift, sway if foot == 'l' else -sway, z))

    over('l', 0)
    s.move(0.8 * pace, foot='r', to=(NEAR, -y, 0), lift=0.012)
    over('r', 0)
    s.move(0.8 * pace, foot='l', to=(NEAR, y, 0), lift=0.012)
    over('l', AHEAD)
    s.move(1.6 * pace, foot='r', to=(far, -y, ground), lift=clear)
    s.move(1.0 * pace, body=((NEAR + far) / 2, 0, ground / 2))
    over('r', behind, ground / 2)
    s.move(1.6 * pace, foot='l', to=(far, y, ground), lift=clear)
    s.move(1.0 * pace, body=(far, 0, ground))
    robot.advance(1.0)
    return s


def across(robot, kind, height):
    """True if the robot stands with both soles past the front face, on top of the platform or on the floor behind the bar."""
    if robot.fallen or robot.tilt > 15:
        return False
    for side in 'lr':
        x, _, z = robot.data.site(f'{side}_sole').xpos
        if x - 0.0675 < 0.115 or abs(z - (height if kind == 'step' else 0)) > 0.003:
            return False
    return True
