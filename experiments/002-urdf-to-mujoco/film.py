# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Film of experiment 002: the URDF import and the ISSR model moving through the same poses.

    python experiments/002-urdf-to-mujoco/film.py        # writes clip.mp4
"""
import math
import sys
from pathlib import Path

import imageio_ffmpeg
import mujoco
import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
import run  # noqa: E402
from issr_ainex import study_film as sf  # noqa: E402

SIZE, PANEL, FPS = (1920, 1080), (630, 800), 25
SECONDS_PER_POSE, KEYS = 1.0, 11


def staged(colour):
    """Same light, sky and floor for both robots."""
    def edit(spec):
        spec.add_texture(name='sky', type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                         rgb1=[.05, .07, .12], rgb2=[.012, .018, .032], width=128, height=768)
        spec.worldbody.add_light(pos=[1.5, -.8, 2.5], dir=[-.5, .27, -.8], castshadow=False)
        for geom in spec.geoms:
            geom.material, geom.rgba = '', colour
        spec.visual.global_.offwidth, spec.visual.global_.offheight = PANEL
    return edit


def main():
    reference = run.import_urdf(run.HERE / 'ainex.urdf', staged([.13, .42, .85, 1]))
    spec = mujoco.MjSpec.from_file(str(run.ROOT / 'model' / 'ainex.xml'))
    staged([.90, .47, .13, 1])(spec)
    model = spec.compile()
    links, joints = run.names(reference)
    pair = []
    for m in (reference, model):
        option = mujoco.MjvOption()
        option.geomgroup[:] = 0
        option.geomgroup[1 if m is reference else 2] = 1  # the visual meshes
        pair.append((m, mujoco.MjData(m), mujoco.Renderer(m, PANEL[1], PANEL[0]), option, [m.body(n).id for n in links]))
    camera = mujoco.MjvCamera()
    camera.lookat[:], camera.distance, camera.azimuth, camera.elevation = (0, 0, .02), .95, 150, -10

    # Random poses inside the range that both the URDF and the servos allow, joined smoothly.
    usable = run.usable_ranges(reference)
    low, high = np.array([usable[n]['usable'] for n in joints]).T
    rng = np.random.default_rng(run.SEED)
    keys = np.vstack([np.zeros(len(joints)), rng.uniform(.55 * low, .55 * high, (KEYS - 1, len(joints))), np.zeros(len(joints))])

    writer = imageio_ffmpeg.write_frames(str(run.HERE / 'clip.mp4'), SIZE, fps=FPS, codec='libx264', quality=None,
                                         macro_block_size=8, output_params=['-crf', '21', '-preset', 'veryfast', '-movflags', '+faststart'])
    writer.send(None)
    worst = 0.0
    frames = int((len(keys) - 1) * SECONDS_PER_POSE * FPS)
    for f in range(frames + FPS):
        t = min(f / FPS / SECONDS_PER_POSE, len(keys) - 1 - 1e-9)
        i, u = int(t), t - int(t)
        u = .5 - .5 * math.cos(math.pi * min(1, u / .8))
        angles = (1 - u) * keys[i] + u * keys[i + 1]
        images, points = [], []
        for m, d, renderer, option, bodies in pair:
            run.set_pose(m, d, joints, [0, 0, 0, 1, 0, 0, 0], angles)
            mujoco.mj_forward(m, d)
            renderer.update_scene(d, camera, option)
            images.append(renderer.render().copy())
            points.append(d.xpos[bodies].copy())
        gap = float(np.linalg.norm(points[0] - points[1], axis=1).max())
        worst = max(worst, gap)
        blend = ((images[0].astype(np.uint16) + images[1]) // 2).astype(np.uint8)
        tiles = [(Image.fromarray(image), text, '', None) for image, text in
                 zip((images[0], images[1], blend), ('Hiwonder URDF', 'ISSR MuJoCo model', 'Both, one over the other'))]
        page = sf.mosaic('25 links, the same place in every pose', tiles, 3, foot=f'Largest distance so far: {worst * 1e9:.2f} billionths of a metre')
        writer.send(np.ascontiguousarray(page))
    writer.close()
    print(f'clip.mp4: {(frames + FPS) / FPS:.0f} s, largest link distance {worst:.2e} m')


if __name__ == '__main__':
    main()
