# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Line following, filmed or live.

    python experiments/009-line-following/demo.py           # writes clip.mp4
    python experiments/009-line-following/demo.py --live    # MuJoCo viewer
    python experiments/009-line-following/demo.py --corner    # writes clip-corner.mp4: lost at a 135 degree corner
"""
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from run import AZIMUTH, LOGO_AT, LineFollower, make, off_line  # noqa: E402
from issr_ainex.film import Film, follow_camera, live  # noqa: E402
from issr_ainex.vision import HZ, draw_line  # noqa: E402


def follow(robot, say=print, limit=60):
    say('Following the line')
    follower = LineFollower(robot, say)
    robot.advance(.5)
    while robot.data.time < limit and not follower.done and not robot.fallen:
        follower.update()
        if follower.missing > 1.6 * HZ:
            say('End of the line')
            break
        robot.advance(1 / HZ)
    robot.stop()
    robot.advance(1.5)


def miss(robot, say=print):
    """The search turn ends before the line comes into view."""
    say('135 degree corner')
    follower = LineFollower(robot, say)
    robot.advance(.5)
    while robot.data.time < 20 and not follower.done:
        follower.update()
        robot.advance(1 / HZ)
    say('Line lost: the search stopped after a 70 degree turn, the line leaves at 135')
    robot.advance(3)


if __name__ == '__main__':
    os.environ.setdefault('AINEX_ARENA', '1')  # films and live windows in the ISSR arena
    corner = '--corner' in sys.argv
    robot, points = make('sharp corner' if corner else 's-bend')
    if not corner:
        robot.reset(xy=(0, .04), yaw=.2)
    if '--live' in sys.argv:
        live(robot, follow)
    else:
        name = 'clip-corner.mp4' if corner else 'clip.mp4'
        camera = follow_camera(robot, 1.4, AZIMUTH, -25)
        with Film(HERE / name, robot, camera=camera, head_view=True, logo_at=LOGO_AT) as film:
            film.follow = True
            film.overlay = draw_line
            (miss if corner else follow)(robot, lambda text: setattr(film, 'caption', text))
        print('distance from the line where it stopped, m:', round(off_line(points, robot.position[:2])[0], 3))
