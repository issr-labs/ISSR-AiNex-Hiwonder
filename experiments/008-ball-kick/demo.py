# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Find the ball, walk to it, kick it. Filmed or live.

    python experiments/008-ball-kick/demo.py           # writes clip.mp4
    python experiments/008-ball-kick/demo.py --live    # MuJoCo viewer
    python experiments/008-ball-kick/demo.py --wide    # writes clip-wide.mp4: ball too small in a 120 degree view
"""
import math
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from run import Kicker, make, start_of  # noqa: E402
from issr_ainex.film import Film, follow_camera, live  # noqa: E402
from issr_ainex.vision import draw_blob, look  # noqa: E402


def script(robot, say=print):
    ball = robot.data.body('ball')
    kicker = Kicker(robot, say)
    kicker.run()
    if kicker.kicks:
        say(f'Ball {math.hypot(*(ball.xpos - robot.position)[:2]):.1f} m away')
        kicker.wait(2)


def lose(robot, say=print):
    """Trial 1 with the 120 degree view at 160 x 120: the ball is 2 to 3 pixels wide and drops out of the picture."""
    note = '120 degree view at 160 x 120, ball 2 to 3 pixels wide: '
    Kicker(robot, lambda text: say(note + text[0].lower() + text[1:])).run(seconds=14)
    say(note + 'lost again and again')
    robot.stop()
    robot.advance(2)


if __name__ == '__main__':
    os.environ.setdefault('AINEX_ARENA', '1')  # films and live windows in the ISSR arena
    wide = '--wide' in sys.argv
    robot = make(*start_of(1), 120) if wide else make(.9, math.radians(75))
    if '--live' in sys.argv:
        live(robot, script)
    else:
        camera = follow_camera(robot, 1.25, 140, -20)
        with Film(HERE / ('clip-wide.mp4' if wide else 'clip.mp4'), robot, camera=camera, head_view=True) as film:
            film.follow = True
            film.overlay = lambda image: draw_blob(image, 'red')
            if wide:  # show the 160 x 120 picture that the robot uses, enlarged
                film.overlay = lambda image: draw_blob(look(robot), 'red').repeat(2, 0).repeat(2, 1)
            (lose if wide else script)(robot, lambda text: setattr(film, 'caption', text))
