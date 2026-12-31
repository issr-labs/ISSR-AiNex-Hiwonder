# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Experiment 009: walk along a black line on the floor, seen by the head camera.

    python experiments/009-line-following/run.py              # all curves, writes results.json
    python experiments/009-line-following/run.py corner       # one curve
"""
import json
import math
import sys
from multiprocessing import Pool
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from issr_ainex.arena import compiled  # noqa: E402
from issr_ainex.film import stage  # noqa: E402
from issr_ainex.robot import SimRobot  # noqa: E402
from issr_ainex.vision import HZ, SIZE, find_line, focal, look, on_floor, set_field_of_view  # noqa: E402

SCENE = HERE.parents[1] / 'model' / 'scenes' / 'vision_line.xml'
WIDTH = 0.025  # m
TILT = -0.65  # rad, head
AZIMUTH, LOGO_AT = 90, (0.3, -0.4)  # side the film is seen from, and the wordmark on the floor beside the line


def path_points(pieces, step=0.02):
    """Line from pieces (length in m, turn in degrees over that length; length 0 is a sharp corner)."""
    x, y, a, points = 0.0, 0.0, 0.0, [(0.0, 0.0)]
    for length, turn in pieces:
        turn = math.radians(turn)
        if length == 0:
            a += turn
            continue
        n = round(length / step)
        for _ in range(n):
            a += turn / n / 2
            x, y = x + length / n * math.cos(a), y + length / n * math.sin(a)
            a += turn / n / 2
            points.append((x, y))
    return np.array(points)


CURVES = {  # radius of the bends in the comment
    'straight': [(2.5, 0)],
    's-bend': [(.4, 0), (1.1, 70), (1.1, -70), (.3, 0)],  # 0.90 m
    'half circle': [(.4, 0), (2.2, 180), (.3, 0)],  # 0.70 m
    'tight bend': [(.6, 0), (.55, 90), (.8, 0)],  # 0.35 m
    'corner': [(.8, 0), (0, 90), (.8, 0)],
    'sharp corner': [(.8, 0), (0, 135), (.8, 0)],
}


def make(curve, view=None):
    points = path_points(CURVES[curve])
    spec = mujoco.MjSpec.from_file(str(SCENE))
    for a, b in zip(points[:-1], points[1:]):
        length = float(np.linalg.norm(b - a))
        yaw = math.atan2(*(b - a)[::-1])
        spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[length / 2 + .003, WIDTH / 2, .0004],
                                pos=[*(a + b) / 2, .0004], quat=[math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)],
                                material='line', contype=0, conaffinity=0)
    robot = SimRobot(model=compiled(spec))
    stage(robot.model, AZIMUTH, LOGO_AT)
    if view:
        set_field_of_view(robot, view)
    return robot, points


class LineFollower:
    """Walks toward the line a step ahead. Decides from the camera, the head servos and the IMU only."""

    def __init__(self, robot, say=lambda text: None):
        self.robot, self.say, self.f = robot, say, focal(robot)
        self.side, self.missing, self.done = 1, 0, False
        robot.set_joints({'head_tilt': TILT, 'head_pan': 0})

    def aim(self):
        """The nearest seen point of the line at least 0.22 m ahead, on the floor."""
        points = []
        for spot in find_line(look(self.robot)):
            if spot:
                right = math.atan2(spot[0] + .5 - SIZE[0] / 2, self.f)
                up = -math.atan2(spot[1] + .5 - SIZE[1] / 2, self.f)
                point = on_floor(self.robot, right, up)
                if point is not None and math.hypot(*point) < 1.2:
                    points.append(point)
        ahead = [p for p in points if math.hypot(*p) > .22]
        return min(ahead, key=lambda p: math.hypot(*p)) if ahead else (points[-1] if points else None)

    def update(self):
        point = self.aim()
        if point is None:
            self.missing += 1
            if self.missing <= 1.6 * HZ:  # the last part seen lies about 0.2 m ahead: walk that far
                self.robot.walk(.15, 0, 0)
            elif self.missing > 6 * HZ:
                self.robot.stop()
                self.done = True
            else:
                if self.missing <= 1.6 * HZ + 1:
                    self.say('Line out of sight: turning to look for it')
                self.robot.walk(0, 0, .5 * self.side)
            return
        if self.missing > 1.6 * HZ:
            self.say('Following the line')
        self.missing = 0
        angle = math.atan2(point[1], point[0])
        if abs(angle) > .1:
            self.side = 1 if angle > 0 else -1
        speed = .15 if abs(angle) < .35 else .08 if abs(angle) < .8 else 0
        self.robot.walk(speed, 0, float(np.clip(2.2 * angle, -.5, .5)))


def off_line(points, xy):
    """Distance from the line and progress along it (0 to 1)."""
    d = np.linalg.norm(points - xy, axis=1)
    i = int(d.argmin())
    return float(d[i]), i / (len(points) - 1)


def trial(curve, seed, view=None, limit=70.0):
    rng = np.random.default_rng(seed)
    robot, points = make(curve, view)
    side, heading = float(rng.uniform(-.05, .05)), float(rng.uniform(-.26, .26))
    robot.reset(xy=(0, side), yaw=heading)
    follower = LineFollower(robot)
    robot.advance(.5)
    distances, progress = [], 0.0
    while robot.data.time < limit and not robot.fallen and not follower.done:
        follower.update()
        robot.advance(1 / HZ)
        d, p = off_line(points, robot.position[:2])
        if p < 1 and p <= progress + .15:  # beyond the end there is no line to measure against
            distances.append(d)
            progress = max(progress, p)
        if p >= .97 and progress > .85:
            progress = 1.0
            break
    row = {'curve': curve, 'seed': seed, 'view_deg': view or 62, 'start_offset_mm': round(side * 1000),
           'start_heading_deg': round(math.degrees(heading)), 'mean_distance_mm': round(1000 * float(np.mean(distances))),
           'max_distance_mm': round(1000 * float(np.max(distances))), 'completed_percent': round(100 * progress),
           'fell': bool(robot.fallen), 'time_s': round(robot.data.time, 1)}
    robot.close()
    return row


def job(args):
    return trial(*args)


if __name__ == '__main__':
    path = HERE / 'results.json'
    rows = json.loads(path.read_text()) if path.exists() else []
    curves = sys.argv[1:] or list(CURVES)
    rows = [r for r in rows if r['curve'] not in curves]
    jobs = [(curve, seed, view) for curve in curves for seed in range(3)
            for view in ((None, 120) if curve == 's-bend' and seed < 2 else (None,))]
    with Pool(min(3, len(jobs))) as pool:  # the trials are independent
        for row in pool.imap(job, jobs):
            rows.append(row)
            print(row, flush=True)
            path.write_text(json.dumps(rows, indent=1) + '\n')
