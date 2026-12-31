# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Wave, bow, squat, dance, a step and a hurdle.

    python experiments/006-actions-and-steps/demo.py                  # writes clip.mp4
    python experiments/006-actions-and-steps/demo.py --live           # actions in the MuJoCo viewer
    python experiments/006-actions-and-steps/demo.py --live step      # or hurdle
"""
import json
import os
import subprocess
import sys
from pathlib import Path

import imageio_ffmpeg

from moves import ACTIONS, REST, feet_across, obstacle_robot, play

from issr_ainex.film import Film, live, say

HERE = Path(__file__).resolve().parent
RESULTS = json.loads((HERE / 'results.json').read_text())


def actions(robot, say=say):
    robot.reset()
    play(robot, [(0.8, REST)])
    for name, keys in ACTIONS.items():
        say(name.capitalize())
        play(robot, keys)
        robot.advance(0.2)


def obstacle(robot, kind, height, say=say):
    robot.reset()
    say(f'{kind.capitalize()}, {height} mm')
    feet_across(robot, kind, height / 1000)


if __name__ == '__main__':
    os.environ.setdefault('AINEX_ARENA', '1')  # films and live windows in the ISSR arena
    kind = sys.argv[-1] if sys.argv[-1] in ('step', 'hurdle') else None
    if '--live' in sys.argv:
        height = RESULTS[kind]['highest_mm'] if kind else 0
        robot = obstacle_robot(kind, height / 1000)
        live(robot, (lambda r: obstacle(r, kind, height)) if kind else actions)
    else:
        # one film per scene, then joined
        step, hurdle = RESULTS['step']['highest_mm'], RESULTS['hurdle']['highest_mm']
        scenes = [(None, 0, ''), ('step', step, ''), ('hurdle', hurdle, ''),
                  ('hurdle', hurdle + 5, ': falls, the left shin hits the bar')]
        names = []
        for k, height, note in scenes:
            robot = obstacle_robot(k, height / 1000)
            names.append(HERE / f'part{len(names)}.mp4')
            with Film(names[-1], robot) as film:
                def say(text):
                    film.caption = text + note
                if k:
                    film.camera.azimuth, film.camera.distance = 115, 1.1
                    film.logo_at = -0.15, -0.35
                    obstacle(robot, k, height, say)
                else:
                    film.camera.azimuth = 165
                    actions(robot, say)
        listing = HERE / 'parts.txt'
        listing.write_text(''.join(f"file '{n.name}'\n" for n in names))
        subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), '-loglevel', 'error', '-y', '-f', 'concat', '-i', str(listing),
                        '-c', 'copy', '-movflags', '+faststart', str(HERE / 'clip.mp4')], check=True)
        for n in names + [listing]:
            n.unlink()
