# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Experiment 001: film the largest push survived beside the first push that fells the robot."""
import json
import sys
from pathlib import Path

import mujoco
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import issr_ainex  # noqa: E402
from issr_ainex.film import floor_logo, logo, stage  # noqa: E402

HERE = Path(__file__).resolve().parent
WIDTH, HEIGHT, FPS = 420, 420, 20
START, END = 0.7, 3.2  # seconds of simulated time shown


def film(force, title):
    model, data = issr_ainex.load()
    body = model.body('body_link').id
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [-0.07, 0, 0.17]
    camera.distance, camera.azimuth, camera.elevation = 0.95, 90, -8
    stage(model, camera.azimuth)
    floor_logo(model, camera.azimuth, at=(-0.07, -0.18), width=0.5)
    font = ImageFont.load_default(size=24)
    frames, fallen = [], False
    with mujoco.Renderer(model, height=HEIGHT, width=WIDTH) as renderer:
        while data.time < END:
            data.xfrc_applied[body, :] = 0
            pushing = 1.0 <= data.time < 1.1
            if pushing:
                data.xfrc_applied[body, 0] = -force  # from the front
            mujoco.mj_step(model, data)
            fallen = fallen or issr_ainex.tilt_degrees(data) > issr_ainex.FALLEN_TILT
            if data.time >= START + len(frames) / FPS:
                renderer.update_scene(data, camera)
                frame = Image.fromarray(renderer.render())
                draw = ImageDraw.Draw(frame)
                draw.text((16, 12), title, font=font, fill=(20, 30, 50))
                if 1.0 <= data.time < 1.35:
                    draw.text((16, 46), '<<  push', font=font, fill=(200, 40, 30))
                elif fallen:
                    draw.text((16, 46), 'fell', font=font, fill=(200, 40, 30))
                frames.append(frame)
    return frames


def main():
    survived = json.loads((HERE / 'results.json').read_text(encoding='utf-8'))
    force = survived['survives_newtons']['front']
    falls = force + survived['step_newtons']
    frames, plate = [], logo(176)
    for left, right in zip(film(force, f'{force:.1f} N from the front'), film(falls, f'{falls:.1f} N from the front')):
        pair = Image.new('RGB', (2 * WIDTH + 4, HEIGHT), 'white')
        pair.paste(left, (0, 0))
        pair.paste(right, (WIDTH + 4, 0))
        pair.paste(plate, (pair.width - plate.width - 8, 8))
        frames.append(pair.quantize(colors=128, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE))
    durations = [1000 // FPS] * (len(frames) - 1) + [1500]
    frames[0].save(HERE / 'push.gif', save_all=True, append_images=frames[1:], duration=durations, loop=0, optimize=True)
    print(f'wrote push.gif: {len(frames)} frames, {(HERE / "push.gif").stat().st_size / 1e6:.2f} MB')


if __name__ == '__main__':
    main()
