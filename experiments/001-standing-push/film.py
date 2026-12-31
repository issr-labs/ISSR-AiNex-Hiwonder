# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Film of the standing push: the strongest push it survives beside the first one that brings it down.

    python experiments/001-standing-push/film.py        # writes clip.mp4 and poster.jpg
"""
import json
import sys
from pathlib import Path

import mujoco

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
import issr_ainex  # noqa: E402
from issr_ainex import study_film as sf  # noqa: E402
from issr_ainex.arena import arena_model  # noqa: E402

R = json.loads((HERE / 'results.json').read_text(encoding='utf-8'))
SIDES = [('front', 'Push from the front', (-1, 0), 60), ('left', 'Push from the left', (0, -1), 150)]
SLOW, END = 3, 2.6  # times slower, seconds of simulated time


def fall_of(newtons, way):
    """States every 1/(FPS * SLOW) s, and when it fell."""
    model, data = issr_ainex.load()
    body, states, fell = model.body('body_link').id, [], None
    while data.time < END:
        pushing = .5 <= data.time < .6
        data.xfrc_applied[body, :2] = (newtons * way[0], newtons * way[1]) if pushing else 0
        mujoco.mj_step(model, data)
        if fell is None and issr_ainex.tilt_degrees(data) > issr_ainex.FALLEN_TILT:
            fell = data.time
        if data.time >= len(states) / sf.FPS / SLOW:
            states.append(data.qpos.copy())
    return states, fell


def pictures():
    for key, heading, way, azimuth in SIDES:
        strong = R['survives_newtons'][key]
        cases = [strong, strong + R['step_newtons']]
        runs = [fall_of(n, way) for n in cases]
        scene = sf.Replay(arena_model(issr_ainex.SCENE, azimuth))
        assert runs[0][1] is None and runs[1][1] is not None
        for i in range(len(runs[0][0])):
            t, tiles = i / sf.FPS / SLOW, []
            for newtons, (states, fell) in zip(cases, runs):
                q = states[min(i, len(states) - 1)]
                down = fell is not None and t >= fell
                state = 'FELL' if down else 'PUSH' if .5 <= t < .6 else 'STANDS' if t > 2.3 else ''
                colour = sf.RED if down else sf.AMBER if state == 'PUSH' else sf.GREEN if state else None
                tiles.append((scene.shot(q, sf.camera([q[0], q[1], .17], .95, azimuth, -8), (930, 760)), f'{newtons:g} N for 0.1 s', state, colour))
            yield sf.mosaic(f'{heading}: half a newton decides', tiles, 2, foot=f'{SLOW} times slower')
        yield from sf.hold(sf.mosaic(f'{heading}: half a newton decides', tiles, 2, foot=f'{SLOW} times slower'), 1.2)


if __name__ == '__main__':
    scene = sf.Replay(arena_model(issr_ainex.SCENE, 130))
    q = fall_of(R['survives_newtons']['front'] + R['step_newtons'], (-1, 0))[0]
    scene.shot(q[round(1.0 * sf.FPS * SLOW)], sf.camera([0, 0, .12], 1.0, 130, -6)).save(HERE / 'poster.jpg', quality=92)
    print(f'{sf.write(HERE / "clip.mp4", pictures()) / sf.FPS:.0f} s')
