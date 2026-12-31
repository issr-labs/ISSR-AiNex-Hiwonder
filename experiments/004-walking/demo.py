# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Walking demonstration.

    python experiments/004-walking/demo.py           # writes clip.mp4
    python experiments/004-walking/demo.py --live    # runs in the MuJoCo viewer
"""
import math
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from issr_ainex.film import Film, live, say  # noqa: E402
from issr_ainex.robot import SimRobot  # noqa: E402

SURVIVED, FELL = 8.0, 11.0   # N, pushes from the left while walking


def push(robot, newtons):
    """A force on the body for 0.1 s from the robot's left."""
    c, s = math.cos(robot.yaw), math.sin(robot.yaw)
    body = robot.model.body('body_link').id
    robot.data.xfrc_applied[body, :2] = newtons * np.array([s, -c])
    robot.advance(0.1)
    robot.data.xfrc_applied[body, :] = 0


def script(robot, say=say):
    robot.reset()
    say('Forward, commanded 0.25 m/s')
    robot.walk(0.25, heading=0)
    robot.advance(6)
    say('Turn left')
    robot.walk(0, heading=math.pi / 2)
    robot.advance(6)
    say('Back')
    robot.walk(-0.10, heading=math.pi / 2)
    robot.advance(3)
    say(f'Walking, push from the left: {SURVIVED:g} N for 0.1 s')
    robot.walk(0.15, heading=math.pi / 2)
    robot.advance(3)
    push(robot, SURVIVED)
    robot.advance(3)
    say('Stop')
    robot.stop()
    robot.advance(1.5)


def failure(robot, say=say):
    robot.reset()
    say(f'{FELL:g} N on one foot: tips over the edge of the right foot')
    robot.walk(0.15, heading=0)
    robot.advance(3.5)   # half way through a gait cycle, only the right foot is down
    push(robot, FELL)
    robot.advance(2.5)


if __name__ == '__main__':
    os.environ.setdefault('AINEX_ARENA', '1')  # films and live windows in the ISSR arena
    robot = SimRobot()
    if '--live' in sys.argv:
        live(robot, script)
    else:
        with Film(HERE / 'clip.mp4', robot) as film:
            def say(text):
                film.caption = text
            script(robot, say)
            film.camera.lookat[:] = 0, 0, 0.2
            failure(robot, say)
