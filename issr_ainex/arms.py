# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Hands and arms of the AiNex: finger contact shapes, arm inverse kinematics, block finding, grip and release.

    robot = SimRobot(model=hand_model('model/scenes/hands_table.xml'))
    hands = Hands(robot, table=0.125)
    hands.rest('r'); hands.look_down(); robot.advance(1)
    blocks = hands.find(robot.camera())          # {'red': (x, y, turn), ...} on the table, body frame
    hands.pick('r', blocks['red']); hands.place('r', (0.115, -0.133))

Nothing holds a block except contact and friction between it and the fingers.
"""
import math
from pathlib import Path

import cv2
import mujoco
import numpy as np

from .arena import compiled
from . import ROOT
from .policy import LEGS, STANCE
from .servos import reach

FINGER_FRICTION = [1.0, 0.02, 0.001]
OPEN, CLOSED = 0.75, -0.5  # gripper angle of the right hand, radians; the left hand has the opposite sign
TURN_WEIGHT = .010  # weight of the jaw heading in the inverse kinematics, metres per radian
SQUEEZE = 0.10  # rad the gripper servo is asked to go past the point where it met the block
SIDE = {'l': 1, 'r': -1}
MIRROR = np.array([1, -1, 1, -1])  # right arm angles to left arm angles
STARTS = np.array([[.9, 1.5, 0, -.6], [.5, 1.6, -.7, -.2], [.7, 1.25, .5, -.3], [.9, 1.87, .58, -.48]])  # right arm
REST = np.array([-.4, 1.1, 0, -1.7])  # right arm, elbow bent, hand beside the chest and above table height

# Finger boxes, read from Hiwonder's meshes. Metres from the gripper axis, for the right hand:
# x across the hand, y along it (tips are negative), z towards the fixed finger. (centre, half size, lean)
FIXED = [((-.0205, .045, .003), (.0195, .052, .0150), 0),       # forearm
         ((-.0205, -.0215, .0160), (.0195, .0150, .0020), 0),   # plate
         ((-.0350, -.0470, .0120), (.0045, .0105, .0015), 1),   # two prongs
         ((-.0075, -.0470, .0120), (.0055, .0105, .0015), 1)]
MOVING = [((-.0190, -.0215, -.0145), (.0210, .0120, .0025), 0),
          ((-.0195, -.0405, -.0125), (.0065, .0080, .0015), -1)]
LEAN = math.radians(23)

# HSV ranges, OpenCV scale
COLOURS = {'red': [((0, 110, 50), (9, 255, 255)), ((171, 110, 50), (180, 255, 255))],
           'green': [((45, 90, 40), (88, 255, 255))],
           'blue': [((98, 110, 40), (128, 255, 255))]}
YELLOW = {'yellow': [((20, 110, 70), (36, 255, 255))]}


def hand_model(scene, edit=None):
    """Load a scene and replace the hulls of both hands, which fill the gap between the fingers, by boxes."""
    spec = mujoco.MjSpec.from_file(str(scene))
    for mesh in spec.meshes:  # an included model forgets its mesh folder
        mesh.file = str(ROOT / 'model' / 'meshes' / Path(mesh.file).name)
    for key in list(spec.keys):  # the standing keyframe has no room for the blocks
        spec.delete(key)
    for side, sign in (('l', -1), ('r', 1)):
        axis = np.array(spec.body(f'{side}_gripper_link').pos)
        for link, boxes, origin in ((f'{side}_el_yaw_link', FIXED, axis), (f'{side}_gripper_link', MOVING, np.zeros(3))):
            body = spec.body(link)
            for geom in list(body.geoms):
                if geom.classname.name == 'collision':
                    spec.delete(geom)
            for i, (centre, half, lean) in enumerate(boxes):
                angle = sign * lean * LEAN / 2
                body.add_geom(name=f'{link}_pad{i}', type=mujoco.mjtGeom.mjGEOM_BOX, group=3,
                              pos=origin + np.array(centre) * [1, sign, 1], size=half,
                              quat=[math.cos(angle), math.sin(angle), 0, 0],
                              contype=0, conaffinity=1, condim=6, friction=FINGER_FRICTION, mass=0)
        # the point between the fingertips
        spec.body(f'{side}_el_yaw_link').add_site(name=f'{side}_grip', pos=axis + np.array([-.0195, -.045 * sign, -.014]),
                                                 size=[.003, 0, 0], group=4)
    if edit:
        edit(spec)
    return compiled(spec)


def _largest(mask):
    """Outline of the largest patch in a mask, or None."""
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    shapes, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return max(shapes, key=cv2.contourArea) if shapes else None


class Hands:
    """Both arms of a standing robot in front of a table. All positions are in the body frame, x forward, y left."""

    def __init__(self, robot, table):
        """table: height of the table top above the floor, in metres."""
        self.robot = robot
        m = robot.model
        self.scratch = mujoco.MjData(m)
        self.names = {s: [f'{s}_{j}' for j in ('sho_pitch', 'sho_roll', 'el_pitch', 'el_yaw')] for s in 'lr'}
        self.limits = {n: (max(reach(n)[0], m.joint(n).range[0]), min(reach(n)[1], m.joint(n).range[1]))
                       for s in 'lr' for n in self.names[s]}
        contact = [g for g in range(m.ngeom) if m.geom_group[g] == 3]
        link = {g: m.body(m.geom_bodyid[g]).name for g in contact}
        self.trunk = [g for g in contact if link[g] in ('body_link', 'head_tilt_link', 'r_hip_pitch_link', 'l_hip_pitch_link')]
        self.hand = {s: [g for g in contact if link[g] in (f'{s}_el_yaw_link', f'{s}_gripper_link')] for s in 'lr'}
        self.over, self.outlines = {}, {}
        robot.set_joints(dict(zip(LEGS, STANCE)))  # a fixed stance is steadier than the walking policy on the spot
        self.table = table - self._floor_to_body()

    def _pose(self):
        """Kinematics of the measured joint angles with the body at the origin."""
        d = self.scratch
        d.qpos[:] = self.robot.model.qpos0
        for name, angle in self.robot.joints_now().items():
            d.qpos[self.robot.qadr[name]] = angle
        root = self.robot._root
        d.qpos[root:root + 7] = [0, 0, 0, 1, 0, 0, 0]
        mujoco.mj_forward(self.robot.model, d)
        return d

    def _floor_to_body(self):
        d = self._pose()
        return -min(d.site('l_sole').xpos[2], d.site('r_sole').xpos[2])

    # inverse kinematics
    def solve(self, side, target, start=None, turn=None):
        """Arm angles that bring the grip point to `target` with the hand as close to pointing down as it can.
        With `turn` (rad) the jaws also close along that heading, or at a right angle to it.

        Returns (angles, position error in m, lean of the hand in rad, clearance to the body in m).
        """
        m, d = self.robot.model, self.scratch
        names = self.names[side]
        qadr, vadr = [self.robot.qadr[n] for n in names], [self.robot.vadr[n] for n in names]
        low, high = np.array([self.limits[n] for n in names]).T
        d.qpos[self.robot._root:self.robot._root + 7] = [0, 0, 0, 1, 0, 0, 0]
        site, link = m.site(f'{side}_grip').id, m.body(f'{side}_el_yaw_link').id
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        rows = 7 if turn is None else 8
        j, error, damping = np.zeros((rows, 4)), np.zeros(rows), 2e-6 * np.eye(4)
        mirror = np.ones(4) if side == 'r' else MIRROR
        best = None
        for q0 in ([start] if start is not None else STARTS * mirror):
            q = np.clip(np.array(q0, float), low, high)
            for weight in (.03, .002):  # first the direction, then the position
                for _ in range(60):
                    d.qpos[qadr] = q
                    mujoco.mj_kinematics(m, d)
                    mujoco.mj_comPos(m, d)
                    mujoco.mj_jacSite(m, d, jp, jr, site)
                    turning = jr[:, vadr]
                    xmat = d.xmat[link]
                    hand = xmat[1::3] * SIDE[side]
                    jaw = xmat[2::3]  # the jaws close along this line; keep it level
                    error[:3] = target - d.site_xpos[site]
                    error[3:6] = -weight * hand[1], weight * hand[0], 0  # turn the hand to point down
                    error[6] = -.03 * jaw[2]
                    j[:3], j[3:6] = jp[:, vadr], weight * turning
                    j[6] = .03 * (jaw[1] * turning[0] - jaw[0] * turning[1])
                    if turn is not None:
                        off = turn - math.atan2(jaw[1], jaw[0])
                        off = (off + math.pi / 4) % (math.pi / 2) - math.pi / 4
                        error[7], j[7] = TURN_WEIGHT * off, TURN_WEIGHT * turning[2]
                    step = np.linalg.solve(j.T @ j + damping, j.T @ error)
                    q = np.minimum(np.maximum(q + np.minimum(np.maximum(step, -.2), .2), low), high)
                    if np.abs(step).max() < 1e-4:
                        break
            d.qpos[qadr] = q
            mujoco.mj_kinematics(m, d)
            hand = d.xmat[link].reshape(3, 3)[:, 1] * SIDE[side]
            miss = float(np.linalg.norm(target - d.site_xpos[site]))
            lean = math.acos(float(np.clip(-hand[2], -1, 1)))
            clear = min(mujoco.mj_geomDistance(m, d, a, b, .05, None) for a in self.hand[side] for b in self.trunk)
            cost = miss + .01 * lean + 5 * max(0, .003 - clear)
            if best is None or cost < best[0]:
                best = cost, q.copy(), miss, lean, clear
        return dict(zip(names, best[1])), *best[2:]

    def tip_height(self, side, angles):
        """Height of the lowest point of the hand above the table for these arm angles."""
        m, d = self.robot.model, self.scratch
        for name, angle in angles.items():
            d.qpos[self.robot.qadr[name]] = angle
        d.qpos[self.robot.qadr[f'{side}_gripper']] = OPEN if side == 'r' else -OPEN
        mujoco.mj_kinematics(m, d)
        return min(d.geom_xpos[g][2] - np.abs(d.geom_xmat[g].reshape(3, 3)[2]) @ m.geom_size[g]
                   for g in self.hand[side]) - self.table

    # seeing
    def look_down(self, tilt=-1.0):
        self.robot.set_joints({'head_pan': 0, 'head_tilt': tilt})

    def find(self, image, height=.030, colours=COLOURS, min_area=60, whole=False):
        """Coloured blocks in a head camera picture: {colour: (x, y, turn)}.

        The top face is the brightest part of a block. Its outline is projected on the plane `height` above the table.
        With `whole` the full outline is used instead, for a bin whose rim lies at that height.
        """
        d, m = self._pose(), self.robot.model
        cam = m.camera('head_camera').id
        rows, cols = image.shape[:2]
        focal = rows / 2 / math.tan(math.radians(m.cam_fovy[cam]) / 2)
        hsv = cv2.cvtColor(image, cv2.COLOR_RGB2HSV)
        found, self.outlines = {}, {}
        for colour, ranges in colours.items():
            mask = sum(cv2.inRange(hsv, low, high) for low, high in ranges)
            shape = _largest(mask)
            if shape is None or cv2.contourArea(shape) < min_area:
                continue
            split, _ = cv2.threshold(hsv[..., 2][mask > 0].reshape(-1, 1), 0, 255, cv2.THRESH_OTSU)
            top = _largest(((mask > 0) & (hsv[..., 2] > split)).astype(np.uint8) * 255)
            if whole or top is None or cv2.contourArea(top) < .4 * cv2.contourArea(shape):
                top = shape
            pixel = top.reshape(-1, 2).astype(float)
            rays = np.column_stack([(pixel[:, 0] + .5 - cols / 2) / focal, -(pixel[:, 1] + .5 - rows / 2) / focal,
                                    -np.ones(len(pixel))]) @ d.cam_xmat[cam].reshape(3, 3).T
            scale = (self.table + height - d.cam_xpos[cam][2]) / rays[:, 2]
            if np.any(scale <= 0):
                continue
            face = d.cam_xpos[cam][:2] + scale[:, None] * rays[:, :2]
            (x, y), _, angle = cv2.minAreaRect((face * 1000).astype(np.float32))
            found[colour] = x / 1000, y / 1000, math.radians(angle)
            self.outlines[colour] = shape / [cols, rows]
        return found

    def draw(self, image):
        """Frame what the last find() saw on a head camera picture, for films."""
        image = np.ascontiguousarray(image)
        for name, outline in self.outlines.items():
            x, y, w, h = cv2.boundingRect((outline.reshape(-1, 2) * [image.shape[1], image.shape[0]]).astype(np.int32))
            cv2.rectangle(image, (x - 3, y - 3), (x + w + 3, y + h + 3), (255, 230, 0), 2)
            cv2.putText(image, name, (max(x, 2), max(12, y - 8)), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 230, 0), 1, cv2.LINE_AA)
        return image

    # moving
    def _angles(self, side):
        return np.array([self.robot.goal[n] for n in self.names[side]])

    def move(self, side, goals, seconds):
        """Take the arm through a list of joint poses in a smooth, slow path."""
        points = [self._angles(side)] + [np.array([g[n] for n in self.names[side]]) for g in goals]
        steps = max(2, round(seconds * 100))
        for i in range(1, steps + 1):
            t = i / steps
            at = (t * t * (3 - 2 * t)) * (len(points) - 1)
            k = min(int(at), len(points) - 2)
            self.robot.set_joints(dict(zip(self.names[side], points[k] + (at - k) * (points[k + 1] - points[k]))))
            self.robot.step()

    def line(self, side, start, end, seconds, n=6, turn=None):
        """Straight line of the grip point."""
        q, goals = None, []
        for t in np.linspace(0, 1, n):
            pose, *_ = self.solve(side, np.array(start) + t * (np.array(end) - start), q, turn)
            q = [pose[k] for k in self.names[side]]
            goals.append(pose)
        self.move(side, goals, seconds)

    def _over(self, side, spot):
        """Arm pose above and beside a spot: the way in and out, clear of what stands on the table."""
        return self.solve(side, np.array(spot) + [-.02, .02 * SIDE[side], .045])[0]

    def rest(self, side, seconds=1.0):
        mirror = np.ones(4) if side == 'r' else MIRROR
        way = [self.over.pop(side)] if side in self.over else []
        self.move(side, way + [dict(zip(self.names[side], REST * mirror))], seconds)

    def gripper(self, side, angle):
        self.robot.set_joints({f'{side}_gripper': angle if side == 'r' else -angle})

    def grip(self, side, speed=1.2):
        """Close until the servo lags its goal, which means it has met something. True if it holds something."""
        name = f'{side}_gripper'
        sign = 1 if side == 'r' else -1
        goal = sign * self.robot.goal[name]
        while goal > CLOSED:
            goal -= speed / 100
            self.robot.set_joints({name: sign * goal})
            self.robot.step()
            if sign * self.robot.joints_now()[name] - goal > SQUEEZE:
                for _ in range(3):  # settle the squeeze on what is between the fingers
                    self.robot.set_joints({name: self.robot.joints_now()[name] - sign * SQUEEZE})
                    self.robot.advance(.08)
                return True
        return False

    def holding(self, side):
        """Ask the finger to close a little more. It stays put if something is between the fingers.

        A block can turn in the grip and let the finger follow once, so a finger that moved is asked again.
        """
        name = f'{side}_gripper'
        for _ in range(3):
            before = self.robot.joints_now()[name]
            self.robot.set_joints({name: before - (1 if side == 'r' else -1) * SQUEEZE})
            self.robot.advance(.15)
            if abs(self.robot.joints_now()[name] - before) < .4 * SQUEEZE:
                return True
        return False

    def pick(self, side, spot, grip_height=.019, lift=.045, tip_gap=.003):
        """Fetch the block at spot = (x, y, turn) on the table. True if the gripper holds something after lifting."""
        turn = spot[2]
        low = np.array([*spot[:2], self.table + grip_height])
        for _ in range(3):  # keep the fingertips off the table
            low[2] += max(0, tip_gap - self.tip_height(side, self.solve(side, low, turn=turn)[0]))
        high = low + [0, 0, lift]
        self.gripper(side, OPEN)
        self.over[side] = self._over(side, high)
        self.move(side, [self.over[side], self.solve(side, high, turn=turn)[0]], 1.3)
        self.line(side, high, low, .8, turn=turn)
        self.robot.advance(.1)
        self.outlines = {}
        held = self.grip(side)
        self.line(side, low, high, .8, turn=turn)
        self.at, self.grip_height = high, low[2] - self.table
        return held and self.holding(side)

    def place(self, side, xy, base=.005, lift=.045):
        """Carry what the hand holds to xy, lower it to `base` above its old level and let go."""
        low = np.array([*xy, self.table + self.grip_height + base])
        high = low + [0, 0, lift]
        self.line(side, self.at, high, 1.2)
        self.line(side, high, low, .7)
        self.gripper(side, OPEN)
        self.robot.advance(.3)
        self.line(side, low, high, .6)
        self.over[side] = self._over(side, high)
