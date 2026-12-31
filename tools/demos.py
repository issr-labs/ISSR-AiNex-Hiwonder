# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Menu of the live simulations and their films.

    python tools/demos.py                 # menu: a number runs it live, f and a number plays the film
    python tools/demos.py --tour          # all live simulations one after the other, without a key press
    python tools/demos.py --reel          # joins all films into showreel.mp4 and plays it
    python tools/demos.py --rehearse 20   # runs every live simulation for 20 s and prints its speed
"""
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEMOS = [  # number, title, folder, live command
    ('3', 'Servo commands of the real robot, on the model', '003-sim-to-robot', ['clip.py', '--live']),
    ('4', 'Walking, turning and pushes', '004-walking', ['demo.py', '--live']),
    ('5', "ISSR's own gait", '005-gait-optimisation', ['demo.py', '--live']),
    ('6', 'Wave, bow, squat, dance', '006-actions-and-steps', ['demo.py', '--live']),
    ('6s', 'Step, 25 mm', '006-actions-and-steps', ['demo.py', '--live', 'step']),
    ('6h', 'Hurdle, 15 mm', '006-actions-and-steps', ['demo.py', '--live', 'hurdle']),
    ('7', 'Colour tracking', '007-colour-tracking', ['demo.py', '--live']),
    ('8', 'Find a ball and kick it', '008-ball-kick', ['demo.py', '--live']),
    ('9', 'Line following', '009-line-following', ['demo.py', '--live']),
    ('10', 'Pick and place', '010-pick-and-place', ['demo.py', '--live']),
    ('11', 'Colour sorting', '011-colour-sorting', ['demo.py', '--live']),
    ('12', 'Carry a block to a bin', '012-carry-to-bin', ['demo.py', '--live']),
]


FILMS = [('1', 'How hard a push can it take?', '001-standing-push'), ('2', 'From URDF to MuJoCo', '002-urdf-to-mujoco'),
         ('13', 'How high can it jump?', '013-jump'), ('14', 'What would a backflip need?', '014-backflip'),
         ('15', 'One leg motor dies while walking', '015-dead-motor'), ('16', 'Rough ground', '016-rough-ground')]
TOUR = {'4': 21, '5': 20, '6': 36, '6s': 14, '6h': 14, '7': 31, '8': 24, '9': 38, '10': 36, '11': 32, '12': 37}  # seconds of each live simulation
REEL = ['004-walking', '005-gait-optimisation', '013-jump', '014-backflip', '015-dead-motor', '016-rough-ground', '001-standing-push',
        '006-actions-and-steps', '007-colour-tracking', '008-ball-kick', '009-line-following', '010-pick-and-place', '011-colour-sorting',
        '012-carry-to-bin', '003-sim-to-robot', '002-urdf-to-mujoco']


def film_of(folder):
    """The film with its question and answer cards, or the plain clip."""
    framed = ROOT / 'experiments' / folder / 'film.mp4'
    return framed if framed.exists() else framed.with_name('clip.mp4')


def show(path):
    if sys.platform == 'win32':
        os.startfile(path)
    else:
        subprocess.run(['open' if sys.platform == 'darwin' else 'xdg-open', str(path)])


def tour():
    for demo in DEMOS:
        if demo[0] in TOUR:
            print(demo[1], flush=True)
            run(demo, AINEX_REHEARSE=str(TOUR[demo[0]]))


def reel(play=True):
    out = ROOT / 'showreel.mp4'
    films = [film_of(f) for f in REEL]
    if not out.exists() or out.stat().st_mtime < max(f.stat().st_mtime for f in films):
        import imageio_ffmpeg
        same = 'scale=1920:1080:force_original_aspect_ratio=decrease,pad=1920:1080:(ow-iw)/2:(oh-ih)/2:color=0x070b13,setsar=1,fps=25,format=yuv420p'
        inputs = [x for f in films for x in ('-i', str(f))]
        graph = ''.join(f'[{i}:v]{same}[v{i}];' for i in range(len(films))) + ''.join(f'[v{i}]' for i in range(len(films))) + f'concat=n={len(films)}:v=1:a=0'
        subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), '-v', 'error', '-y', *inputs, '-filter_complex', graph, '-c:v', 'libx264', '-crf', '22',
                        '-preset', 'veryfast', '-movflags', '+faststart', str(out)], check=True)
    if play:
        show(out)


def run(demo, **env):
    folder = ROOT / 'experiments' / demo[2]
    return subprocess.run([sys.executable, str(folder / demo[3][0]), *demo[3][1:]], cwd=ROOT, env={**os.environ, **env})


def main():
    if '--tour' in sys.argv:
        return tour()
    if '--reel' in sys.argv:
        return reel('--quiet' not in sys.argv)
    if '--rehearse' in sys.argv:
        seconds = sys.argv[sys.argv.index('--rehearse') + 1]
        only = sys.argv[sys.argv.index('--rehearse') + 2:]
        for demo in DEMOS:
            if not only or demo[0] in only:
                print(f'{demo[0]:>3}  {demo[1]}', flush=True)
                code = run(demo, AINEX_REHEARSE=seconds).returncode
                if code:
                    print(f'     stopped with error {code}', flush=True)
        return
    while True:
        print('\nISSR AiNex\n')
        for number, title, *_ in DEMOS:
            print(f'{number:>4}  {title}')
        for number, title, _ in FILMS:
            print(f'{number:>4}  {title} (film)')
        print('\n   a  all live simulations, one after the other\n   r  showreel: all films in one')
        pick = input('\nNumber = live, f and number = film, q = quit: ').strip().lower()
        if pick == 'q':
            return
        if pick in ('a', 'r'):
            tour() if pick == 'a' else reel()
            continue
        film = pick.startswith('f')
        only_film = next((f for f in FILMS if f[0] == pick.removeprefix('f').strip()), None)
        if only_film:
            show(film_of(only_film[2]))
            continue
        demo = next((d for d in DEMOS if d[0] == pick.removeprefix('f').strip()), None)
        if demo is None:
            print('Not in the list.')
        elif film:
            show(film_of(demo[2]))
        else:
            print('Close the window to come back here.')
            run(demo)


if __name__ == '__main__':
    main()
