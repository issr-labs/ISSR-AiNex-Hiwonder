# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""ISSR's own walking gait for the AiNex: foot paths, leg inverse kinematics, no learning.

    robot = SimRobot()
    walker = GaitWalker(robot, Gait(step_length=0.03))
    walker.advance(5)          # walks through robot.set_joints, 100 times per second

The feet swing in turn while the body sways over the standing foot. One period is two steps.
"""
import math
from dataclasses import dataclass, replace

import numpy as np

# Leg geometry in metres, read from model/ainex.xml (left leg; the right leg is its mirror image)
HIP_Y = 0.029                       # hip yaw axis from the middle of the body
HIP_X, HIP_Z = -0.01955, -0.0255    # hip roll axis from the hip yaw axis
THIGH = (-0.00037, -0.09689)        # x, z from hip to knee
SHANK = (0.00104, -0.08908)         # x, z from knee to ankle
STRAIGHT = -(THIGH[1] + SHANK[1])   # hip to ankle with a straight knee


def leg_ik(side, x, y, z, yaw=0.0, pitch=0.0):
    """Leg joint angles that put the ankle at x, y, z in the body frame, foot turned by yaw and pitch.

    side: 'l' or 'r'. The foot stays level across. Raises ValueError if the leg cannot reach.
    """
    mirror = 1 if side == 'l' else -1
    y = y - mirror * HIP_Y
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy, dz = c * x + s * y - HIP_X, -s * x + c * y, z - HIP_Z
    roll = math.atan2(dy, -dz)
    down = math.hypot(dy, dz)
    a, b, reach = math.hypot(*THIGH), math.hypot(*SHANK), math.hypot(dx, down)
    if not abs(a - b) < reach < a + b:
        raise ValueError(f'ankle {reach:.3f} m from the hip, the leg reaches {a + b:.3f} m')
    bend = math.pi - math.acos((a * a + b * b - reach * reach) / (2 * a * b))
    ahead = math.atan2(dx, down) + math.acos((a * a + reach * reach - b * b) / (2 * a * reach))
    lean_a, lean_b = math.atan2(THIGH[0], -THIGH[1]), math.atan2(SHANK[0], -SHANK[1])
    hip = -(ahead - lean_a)                      # rotation about the y axis; negative swings the leg forward
    knee = bend + lean_b - lean_a
    ankle = hip + knee - pitch
    return {f'{side}_hip_yaw': -yaw, f'{side}_hip_roll': -roll, f'{side}_hip_pitch': mirror * hip,
            f'{side}_knee': mirror * knee, f'{side}_ank_pitch': mirror * ankle, f'{side}_ank_roll': -roll}


def both_feet(left, right, lean=0.0):
    """Joint angles for two level feet. left, right: (x, y, z, yaw) of the ankles with the body upright.
    lean tips the body forward (rad)."""
    joints, c, s = {}, math.cos(lean), math.sin(lean)
    for side, (x, y, z, yaw) in (('l', left), ('r', right)):
        joints |= leg_ik(side, c * x - s * z, y, s * x + c * z, yaw, -lean)
    return joints


@dataclass
class Gait:
    """The numbers of a gait. Hiwonder's names for the same quantities are in brackets."""
    step_length: float = 0.02   # m the body moves per step [x_move_amplitude]
    side_step: float = 0.0      # m to the left per step [y_move_amplitude]
    turn: float = 0.0           # rad to the left per step [angle_move_amplitude]
    period: float = 1.0         # s for two steps [period_time]
    lift: float = 0.02          # m the swing foot rises [z_move_amplitude]
    sway: float = 0.02          # m the body moves over the standing foot [y_swap_amplitude]
    drop: float = 0.025         # m the hips sit below straight legs [init_z_offset]
    double: float = 0.3         # part of the period with both feet down [dsp_ratio]
    lean: float = 0.0           # rad forward lean of the body [hip_pitch_offset]
    foot_x: float = 0.0         # m the feet stand ahead of the hips [init_x_offset]
    foot_y: float = 0.0         # m each foot stands outside its hip [init_y_offset]

    @property
    def speed(self):
        return 2 * self.step_length / self.period


HIWONDER = Gait(step_length=0.02, period=1.5, lift=0.015, sway=0.035, drop=0.025, double=0.3, lean=math.radians(15))


def pose(gait, phase, size=1.0):
    """Joint angles at a phase of the gait (0 to 1). size scales the movement, for starting and stopping."""
    swing = (1 - gait.double) / 2            # part of the period one foot is in the air
    stroke = gait.step_length * (2 - 2 * swing)
    feet = []
    body_y = size * gait.sway * math.sin(2 * math.pi * phase)   # towards the left foot in the first half
    for mirror, start in ((1, 0.5), (-1, 0.0)):                 # the right foot swings while the body is left
        p = (phase - start - gait.double / 4) % 1.0
        if p < swing:
            u = p / swing
            go = u - math.sin(2 * math.pi * u) / (2 * math.pi) - 0.5
            up = size * gait.lift * (1 - math.cos(2 * math.pi * u)) / 2
        else:
            go, up = 0.5 - (p - swing) / (1 - swing), 0.0
        scale = go * size * (2 - 2 * swing)
        feet.append((HIP_X + gait.foot_x + go * size * stroke,
                     mirror * (HIP_Y + gait.foot_y) - body_y + scale * gait.side_step,
                     HIP_Z - STRAIGHT + gait.drop + up, scale * gait.turn))
    return both_feet(*feet, lean=gait.lean)


class GaitWalker:
    """Drives a robot with a Gait through its set_joints."""

    def __init__(self, robot, gait, ramp=1.0):
        self.robot, self.gait = robot, gait
        self.ramp = ramp      # periods to grow to the full movement
        self.phase, self.size = 0.0, 0.0
        self.heading = None   # rad in the world; the feet turn to hold it

    def stand(self, seconds=1.0):
        """Move from the present leg angles to the gait's standing pose."""
        now, goal = self.robot.joints_now(), pose(self.gait, 0.0, 0.0)
        steps = max(1, round(seconds * 100))
        for i in range(1, steps + 1):
            u = i / steps
            self.robot.set_joints({n: (1 - u) * now[n] + u * a for n, a in goal.items()})
            self.robot.step()
        self.phase, self.size = 0.0, 0.0

    def step(self, target=1.0):
        rate = 0.01 / self.gait.period
        self.phase = (self.phase + rate) % 1.0
        self.size += float(np.clip(target - self.size, -rate / self.ramp, rate / self.ramp))
        gait = self.gait
        if self.heading is not None:
            error = (self.heading - self.robot.yaw + math.pi) % (2 * math.pi) - math.pi
            gait = replace(gait, turn=float(np.clip(0.5 * error, -0.15, 0.15)))
        self.robot.set_joints(pose(gait, self.phase, self.size))
        self.robot.step()

    def advance(self, seconds):
        for _ in range(round(seconds * 100)):
            self.step()

    def stop(self):
        while self.size > 0:
            self.step(target=0.0)


class Stepper:
    """Slow steps planned in the world: the body moves over one foot before the other foot leaves the floor.

    Positions are in metres in the frame of the robot at the start, x ahead and y to the left.
    Each foot is the point under its ankle; z is the height of the ground there.
    """
    ANKLE = 0.0231   # m from the sole to the ankle

    def __init__(self, robot, drop=0.03, spread=0.008, ahead=0.0):
        self.robot, self.drop = robot, drop
        self.feet = {s: np.array([0.0, m * (HIP_Y + spread), 0.0]) for s, m in (('l', 1), ('r', -1))}
        self.body = np.array([ahead, 0.0, 0.0])   # hips over the feet; z is the ground height the body rides at
        self.lean = 0.0

    def angles(self, body=None, feet=None, lean=None):
        body, feet = self.body if body is None else body, feet or self.feet
        sides = []
        for s in 'lr':
            x, y, z = feet[s] - body
            sides.append((HIP_X + x, y, HIP_Z - STRAIGHT + self.drop + z, 0.0))
        return both_feet(*sides, lean=self.lean if lean is None else lean)

    def move(self, seconds, body=None, foot=None, to=None, lift=0.0, lean=None):
        """Move the body to `body` and, with `foot` ('l' or 'r'), that foot along an arc to `to`."""
        body0, body1 = self.body, self.body if body is None else np.array(body, float)
        lean0, lean1 = self.lean, self.lean if lean is None else lean
        start = self.feet[foot] if foot else None
        for i in range(1, round(seconds * 100) + 1):
            u = i / round(seconds * 100)
            smooth = u * u * (3 - 2 * u)
            feet = dict(self.feet)
            if foot:
                # up first, then across, then down
                across = np.clip((u - 0.25) / 0.5, 0, 1)
                across = across * across * (3 - 2 * across)
                top = max(start[2], to[2]) + lift
                rise = np.clip(u / 0.3, 0, 1)
                fall = np.clip((u - 0.7) / 0.3, 0, 1)
                z = start[2] + (top - start[2]) * rise * rise * (3 - 2 * rise)
                z += (to[2] - top) * fall * fall * (3 - 2 * fall)
                feet[foot] = np.array([*(start[:2] + (np.array(to[:2]) - start[:2]) * across), z])
            self.robot.set_joints(self.angles(body0 + (body1 - body0) * smooth, feet, lean0 + (lean1 - lean0) * smooth))
            self.robot.step()
        self.body, self.lean = body1, lean1
        if foot:
            self.feet[foot] = np.array(to, float)
