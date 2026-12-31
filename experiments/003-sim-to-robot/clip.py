# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Film the same walking command with two values of servo inertia.

    python experiments/003-sim-to-robot/clip.py          # writes clip.mp4
    python experiments/003-sim-to-robot/clip.py --live   # in the viewer
"""
import argparse
import os
import subprocess
import tempfile
from pathlib import Path

from run import GapRobot

from issr_ainex.film import Film, live, say

HERE = Path(__file__).resolve().parent
SCENES = [({'armature': .004}, 'Servo inertia 0.004 kg m2'), ({'armature': .1}, 'Servo inertia 0.1 kg m2')]


def script(robot, label, say=lambda text: None):
    say(f'{label}, walk at 0.15 m/s')
    robot.walk(.15)
    for i in range(700):
        robot.step()
        if robot.fallen:
            say(f'{label}: falls after {i / 100:.1f} s')
            for _ in range(200):
                robot.step()
            return
    say(f'{label}: {robot.position[0]:.2f} m forward in 7 s, no fall')
    robot.advance(1.5)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--live', action='store_true')
    args = parser.parse_args()
    if args.live:
        for setting, label in SCENES:
            print(label, '- close the window for the next one')
            live(GapRobot(1, **setting), lambda r, text=label: script(r, text, say))
        return
    import imageio_ffmpeg
    with tempfile.TemporaryDirectory() as folder:
        parts = []
        for i, (setting, label) in enumerate(SCENES):
            robot = GapRobot(1, **setting)
            parts.append(Path(folder) / f'{i}.mp4')
            with Film(parts[-1], robot) as film:
                script(robot, label, lambda text, f=film: setattr(f, 'caption', text))
        listing = Path(folder) / 'list.txt'
        listing.write_text(''.join(f"file '{p.as_posix()}'\n" for p in parts))
        subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0',
                        '-i', str(listing), '-c', 'copy', '-movflags', '+faststart', str(HERE / 'clip.mp4')], check=True)


if __name__ == '__main__':
    os.environ.setdefault('AINEX_ARENA', '1')  # films and live windows in the ISSR arena
    main()
