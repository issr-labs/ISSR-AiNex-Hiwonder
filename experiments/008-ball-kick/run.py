# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Experiment 008: find a red ball with the head camera, walk to it, line up and kick it.

    python experiments/008-ball-kick/run.py          # 20 trials, writes results.json
    python experiments/008-ball-kick/run.py 3 7      # trials 3 to 7 only
"""
import json
import math
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from issr_ainex.film import stage  # noqa: E402
from issr_ainex.policy import LEGS, STANCE  # noqa: E402
from issr_ainex.robot import SimRobot  # noqa: E402
from issr_ainex.vision import HZ, SIZE, HeadTracker, on_floor, set_field_of_view  # noqa: E402

SCENE = HERE.parents[1] / 'model' / 'scenes' / 'vision_ball.xml'
RADIUS = 0.025
FOOT = 0.045  # m, middle of a foot to the side of the body
KICK_AT = 0.155  # m ahead of the body
STANCE = dict(zip(LEGS, STANCE))


def move(robot, goal, seconds):
    """Move joints smoothly from their present goals."""
    start = {k: robot.goal[k] for k in goal}
    n = round(seconds * 100)
    for i in range(1, n + 1):
        u = (1 - math.cos(math.pi * i / n)) / 2
        robot.set_joints({k: start[k] + (goal[k] - start[k]) * u for k in goal})
        robot.step()


def leg_pose(side, shift, lift=0.0, forward=0.0):
    """Weight over the other foot by `shift` (rad of hip and ankle roll); the kicking leg lifted and swung."""
    sign = {'l': -1, 'r': 1}[side]
    pose = dict(STANCE)
    for s in 'lr':
        pose[f'{s}_hip_roll'] = pose[f'{s}_ank_roll'] = sign * shift
    for joint, change in (('hip_pitch', -lift / 2 - forward), ('knee', lift), ('ank_pitch', lift / 2 - forward)):
        pose[f'{side}_{joint}'] += change if side == 'l' else -change
    return pose


def kick(robot, side):
    move(robot, leg_pose(side, .24), .6)
    move(robot, leg_pose(side, .26, .5, -.15), .4)
    move(robot, leg_pose(side, .26, .35, .55), .2)
    move(robot, leg_pose(side, .26, .4, .1), .3)
    move(robot, leg_pose(side, .24), .3)
    move(robot, dict(STANCE), .6)
    robot.policy.reset()
    robot.stop()


class Kicker:
    """Search, approach, line up, kick. Decides from the camera, the head servos and the IMU only."""

    def __init__(self, robot, say=lambda text: None, size=SIZE):
        self.robot, self.say = robot, say
        self.tracker = HeadTracker(robot, size=size)
        self.kicks, self.retries, self.found_at = 0, 0, None

    def see(self):
        blob = self.tracker.update()
        return None if blob is None else on_floor(self.robot, blob.right, blob.up, RADIUS)

    def wait(self, seconds):
        for _ in range(round(seconds * HZ)):
            self.last = self.see()
            self.robot.advance(1 / HZ)

    def search(self, limit=30.0):
        """Turn on the spot, looking far and near in turn, until the ball is seen twice in a row."""
        self.say('Searching for the ball')
        seen = 0
        for i in range(round(limit * HZ)):
            ball = self.see()
            seen = seen + 1 if ball is not None else 0
            if seen >= 2:
                self.found_at = self.found_at or self.robot.data.time
                return True
            if self.tracker.seen is None:
                far = i // HZ % 2 == 0
                self.robot.set_joints({'head_pan': 0, 'head_tilt': -.35 if far else -.85})
                self.robot.walk(0, 0, .5)
            self.robot.advance(1 / HZ)
            if self.robot.fallen:
                return False
        return False

    def approach(self, limit=40.0):
        """Walk until the ball lies in front of one foot. Returns the foot, or None if the ball was lost."""
        self.say('Walking to the ball')
        side, missing, near = None, 0, 0
        for _ in range(round(limit * HZ)):
            ball = self.see()
            if self.robot.fallen:
                return None
            if ball is None:
                missing += 1
                if missing > HZ:
                    return None
                self.robot.advance(1 / HZ)
                continue
            missing = 0
            x, y = ball
            if side is None or x > .6:
                side = 'l' if y > 0 else 'r'
            off = y - (FOOT if side == 'l' else -FOOT)
            angle = math.atan2(off, max(x, .12))
            if x < KICK_AT + .015:
                near += 1
                self.robot.stop()
                if near >= 6:
                    if abs(off) < .022 and x > .10:
                        return side
                    self.retries += 1
                    self.say('Stepping back to line up again')
                    self.robot.walk(-.1, 0, 0)
                    self.wait(3.0)
                    side, near = None, 0
            elif abs(angle) > .6:
                self.robot.walk(0, 0, .5 * np.sign(angle))
            else:
                speed = .20 if x > .5 else .12 if x > .3 else .07
                self.robot.walk(speed, 0, float(np.clip(2 * angle, -.5, .5)))
            self.robot.advance(1 / HZ)
        return None

    def run(self, seconds=90.0):
        while self.robot.data.time < seconds and not self.robot.fallen:
            if not self.search():
                return
            side = self.approach()
            if side is None:
                continue
            self.say(f'Kicking with the {"left" if side == "l" else "right"} foot')
            self.robot.stop()
            self.wait(.8)
            kick(self.robot, side)
            self.kicks += 1
            self.wait(2.0)
            return


def make(distance, angle, view=None):
    """angle: where the ball lies, rad to the left of straight ahead."""
    robot = SimRobot(SCENE)
    stage(robot.model)
    if view:
        set_field_of_view(robot, view)
    adr = int(robot.model.joint('ball').qposadr[0])
    robot.data.qpos[adr:adr + 3] = distance * math.cos(angle), distance * math.sin(angle), RADIUS
    return robot


def start_of(number):
    """Distance and angle of the ball in a trial."""
    rng = np.random.default_rng(100 + number)
    return rng.uniform(.4, 1.5), rng.uniform(-math.pi, math.pi)


def trial(number, view=None, size=SIZE):
    distance, angle = start_of(number)
    robot = make(distance, angle, view)
    ball = robot.data.body('ball')
    start = ball.xpos[:2].copy()
    kicker = Kicker(robot, size=size)
    before = {}

    def say(text):
        if text.startswith('Kicking'):
            before.update(ball=ball.xpos[:2].copy(), yaw=robot.yaw, body=robot.position[:2].copy(), moved=float(np.linalg.norm(ball.xpos[:2] - start)))
    kicker.say = say
    touched = {'foot': False}
    foot = {robot.model.geom(g).id for g in ('l_foot', 'r_foot')}
    ball_geom = robot.model.geom('ball').id

    def contacts(r):
        for c in r.data.contact[:r.data.ncon]:
            pair = {int(c.geom1), int(c.geom2)}
            touched['foot'] |= ball_geom in pair and bool(pair & foot)
    robot.on_step = contacts
    kicker.run()
    row = {'trial': number, 'view_deg': view or 62, 'picture': f'{size[0]}x{size[1]}', 'ball_distance_m': round(distance, 2),
           'ball_angle_deg': round(math.degrees(angle)), 'found': kicker.found_at is not None,
           'reached': bool(before), 'kicked': False, 'foot_touched_ball': touched['foot'],
           'ball_travel_m': 0.0, 'kick_direction_deg': None, 'line_up_retries': kicker.retries,
           'fell': bool(robot.fallen), 'time_s': round(robot.data.time, 1)}
    if kicker.kicks:
        travel = ball.xpos[:2] - before['ball']
        row['ball_travel_m'] = round(float(np.linalg.norm(travel)), 2)
        row['kick_direction_deg'] = round(math.degrees((math.atan2(travel[1], travel[0]) - before['yaw'] + math.pi)
                                                       % (2 * math.pi) - math.pi))
        row['kicked'] = row['ball_travel_m'] >= .3 and abs(row['kick_direction_deg']) <= 45
    robot.close()
    return row


def job(args):
    return trial(*args)


if __name__ == '__main__':
    first, last = (int(v) for v in sys.argv[1:3]) if len(sys.argv) > 2 else (0, 19)
    path = HERE / 'results.json'
    rows = json.loads(path.read_text()) if path.exists() else []
    # the first five also with the 120 degree view, at two picture sizes
    jobs = [(number, view, size) for number in range(first, last + 1)
            for view, size in ((None, SIZE), (120, SIZE), (120, (320, 240)))[:3 if number < 5 else 1]]
    with Pool(min(3, len(jobs))) as pool:  # the trials are independent
        for row in pool.imap(job, jobs):
            key = row['trial'], row['view_deg'], row['picture']
            rows = [r for r in rows if (r['trial'], r['view_deg'], r['picture']) != key] + [row]
            print(row, flush=True)
            path.write_text(json.dumps(rows, indent=1) + '\n')
