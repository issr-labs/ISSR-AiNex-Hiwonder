# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""ISSR's own gait: Hiwonder's numbers, the fastest gait that never fell, and a gait that falls.

    python experiments/005-gait-optimisation/demo.py           # writes clip.mp4
    python experiments/005-gait-optimisation/demo.py --live    # runs in the MuJoCo viewer
"""
import json
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from issr_ainex.film import Film, live, say  # noqa: E402
from issr_ainex.gait import HIWONDER, Gait, GaitWalker  # noqa: E402
from issr_ainex.robot import SimRobot  # noqa: E402

RESULTS = json.loads((HERE / 'results.json').read_text())
BEST = RESULTS['test'][RESULTS['chosen']]
FAST = Gait(**{k: BEST[k] for k in ('step_length', 'period', 'lift', 'sway', 'drop')})


def label(gait):
    return f'step {1000 * gait.step_length:.0f} mm, period {gait.period:g} s, lift {1000 * gait.lift:.0f} mm'


def walk(robot, gait, seconds):
    robot.reset()
    walker = GaitWalker(robot, gait)
    walker.heading = 0.0
    walker.stand(0.8)
    walker.advance(seconds)
    return walker


def script(robot, say=say):
    say(f"Hiwonder's numbers: {label(HIWONDER)}")
    walk(robot, HIWONDER, 9).stop()
    say(f'Fastest gait that never fell: {label(FAST)}')
    walk(robot, FAST, 9).stop()
    robot.advance(0.5)


def failure(robot, say=say):
    gait = Gait(step_length=0.06, period=0.6, lift=0.02)
    say(f'Falls: {label(gait)}. Rocks further sideways at each step')
    walk(robot, gait, 3)


if __name__ == '__main__':
    os.environ.setdefault('AINEX_ARENA', '1')  # films and live windows in the ISSR arena
    robot = SimRobot()
    if '--live' in sys.argv:
        live(robot, script)
    else:
        with Film(HERE / 'clip.mp4', robot) as film:
            def say(text):
                film.caption = text
                film.camera.lookat[:] = 0, 0, 0.2
            script(robot, say)
            failure(robot, say)
