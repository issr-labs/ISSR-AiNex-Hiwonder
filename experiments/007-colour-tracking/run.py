# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Experiment 007: the head, then the body, follows a moving red ball seen by the head camera.

    python experiments/007-colour-tracking/run.py            # all trials, writes results.json
    python experiments/007-colour-tracking/run.py light      # one group: speed, light, body or wide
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
from issr_ainex.robot import SimRobot  # noqa: E402
from issr_ainex.vision import HZ, HeadTracker, set_field_of_view  # noqa: E402

SCENE = HERE.parents[1] / 'model' / 'scenes' / 'vision_ball.xml'
DISTANCE, HEIGHT = 1.0, 0.33  # m
AZIMUTH = 155  # degrees, side the film is seen from: turns the wordmark on the floor


def place(robot, angle, height=HEIGHT, distance=DISTANCE):
    """Move the target ball. angle: rad to the left of the robot's start direction."""
    robot.data.mocap_pos[0] = distance * math.cos(angle), distance * math.sin(angle), height


def make(light=1.0, view=None):
    robot = SimRobot(SCENE)
    m = robot.model
    stage(m, AZIMUTH)
    m.vis.headlight.diffuse[:] *= light
    m.vis.headlight.ambient[:] *= light
    m.light_diffuse[:] *= light
    if view:
        set_field_of_view(robot, view)
    robot.data.qpos[m.joint('ball').qposadr[0]] = 80  # the floor ball is not used here: out of sight
    return robot


def follow_body(robot):
    """Turn the body when the head looks more than 20 degrees to the side."""
    pan = robot.joints_now()['head_pan']
    robot.walk(0, 0, float(np.clip(-1.2 * pan, -0.5, 0.5)) if abs(pan) > 0.35 else 0.0)


def true_error(robot):
    """Degrees between the camera's middle and the ball: right, up. For scoring only."""
    camera = robot.data.camera('head_camera')
    local = camera.xmat.reshape(3, 3).T @ (robot.data.mocap_pos[0] - camera.xpos)
    return math.degrees(math.atan2(local[0], -local[2])), math.degrees(math.atan2(local[1], -local[2]))


def trial(peak, seed, light=1.0, body=False, view=None, seconds=10.0):
    """peak: highest speed of the ball across the view, degrees per second."""
    rng = np.random.default_rng(seed)
    swing = math.radians(40)
    omega = math.radians(peak) / swing
    phase = rng.uniform(0, 2 * math.pi)
    direction = rng.choice([-1, 1])
    start = rng.uniform(-math.radians(20), math.radians(20))
    robot = make(light, view)

    def ball(t):
        if body:  # circles the robot at a steady speed
            place(robot, start + direction * math.radians(peak) * t, HEIGHT + 0.05 * math.sin(t + phase))
        else:
            ramp = min(1.0, t / 1.0)
            place(robot, ramp * swing * math.sin(omega * t + phase), HEIGHT + ramp * 0.1 * math.sin(0.7 * omega * t))

    tracker = HeadTracker(robot)
    errors, lost, pixels = [], 0, []
    ball(0)
    robot.on_step = lambda r: ball(r.data.time)
    frames = round(seconds * HZ)
    for i in range(frames):
        blob = tracker.update()
        if i >= HZ:  # score after the first second
            errors.append(math.hypot(*true_error(robot)))
            lost += blob is None
            if blob:
                pixels.append(math.hypot(blob.x + .5 - 80, blob.y + .5 - 60))
        if body:
            follow_body(robot)
        robot.advance(1 / HZ)
        if robot.fallen:
            break
    robot.close()
    return {'speed_deg_s': peak, 'light': light, 'body': body, 'view_deg': view or 62, 'seed': seed,
            'mean_error_deg': round(float(np.mean(errors)), 2), 'p95_error_deg': round(float(np.percentile(errors, 95)), 2),
            'mean_error_px': round(float(np.mean(pixels)), 2) if pixels else None,
            'lost_percent': round(100 * lost / len(errors), 1), 'fell': bool(robot.fallen)}


def job(args):
    group, seed, settings = args
    return {'group': group, **trial(seed=seed, **settings)}


GROUPS = {
    'speed': [dict(peak=p) for p in (20, 40, 80, 120, 160, 240, 320)],
    'light': [dict(peak=40, light=v) for v in (0.5, 0.2, 0.1, 0.05)],
    'body': [dict(peak=p, body=True, seconds=20.0) for p in (10, 20, 30)],
    'wide': [dict(peak=p, view=120) for p in (40, 160, 320)],
}

if __name__ == '__main__':
    path = HERE / 'results.json'
    rows = json.loads(path.read_text()) if path.exists() else []
    groups = sys.argv[1:] or list(GROUPS)
    rows = [r for r in rows if r['group'] not in groups]
    jobs = [(group, seed, settings) for group in groups for settings in GROUPS[group] for seed in range(3)]
    with Pool(min(3, len(jobs))) as pool:  # the trials are independent
        for row in pool.imap(job, jobs):
            rows.append(row)
            print(row, flush=True)
            path.write_text(json.dumps(rows, indent=1) + '\n')
