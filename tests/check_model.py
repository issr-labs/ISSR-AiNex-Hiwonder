# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Check the ISSR AiNex model and print what was measured.

    python tests/check_model.py            # checks
    python tests/check_model.py --render   # checks, and saves pictures to docs/images
"""
import argparse
import sys
from pathlib import Path

import mujoco

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import issr_ainex  # noqa: E402


def joint_error(model, step=0.3):
    """Command each joint on its own, without gravity, and return the largest error left."""
    worst = 0.0
    gravity = model.opt.gravity.copy()
    model.opt.gravity[:] = 0
    data = mujoco.MjData(model)
    for i in range(model.nu):
        issr_ainex.reset(model, data)
        data.qpos[2] = 1.0  # clear of the floor
        address = model.jnt_qposadr[model.actuator_trnid[i, 0]]
        target = data.ctrl[i] + (step if data.ctrl[i] <= 0 else -step)
        data.ctrl[i] = target
        while data.time < 1.0:
            mujoco.mj_step(model, data)
        worst = max(worst, abs(data.qpos[address] - target))
    model.opt.gravity[:] = gravity
    return worst


def render(model, data):
    from PIL import Image
    images = issr_ainex.ROOT / 'docs' / 'images'
    images.mkdir(parents=True, exist_ok=True)
    issr_ainex.stand(model, data, seconds=2.0)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [0, 0, 0.19]
    camera.distance, camera.elevation = 0.85, -10
    with mujoco.Renderer(model, height=900, width=720) as renderer:
        shots = []
        for azimuth in (180, 135, 90):
            camera.azimuth = azimuth
            renderer.update_scene(data, camera)
            shots.append(Image.fromarray(renderer.render()))
    sheet = Image.new('RGB', (sum(s.width for s in shots), shots[0].height), 'white')
    x = 0
    for shot in shots:
        sheet.paste(shot, (x, 0))
        x += shot.width
    sheet.save(images / 'ainex-stand.png')
    print('pictures: docs/images/ainex-stand.png')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--render', action='store_true')
    args = parser.parse_args()

    model, data = issr_ainex.load()
    mass = float(model.body_subtreemass[model.body('body_link').id])
    print(f'joints: {model.nu}, mass: {mass:.3f} kg')
    assert model.nu == 24

    sole = [data.site(f'{s}_sole').xpos[2] for s in 'rl']
    print(f'soles at {sole[0] * 1000:.2f} and {sole[1] * 1000:.2f} mm')
    assert max(abs(z) for z in sole) < 0.001

    error = joint_error(model)
    print(f'joint command: largest error {error * 1000:.1f} mrad over 24 joints')
    assert error < 0.05

    ok, tilt, load = issr_ainex.stand(model, data)
    print(f'stand 10 s: {"stays up" if ok else "FALLS"}, worst tilt {tilt:.2f} deg, '
          f'peak servo load {load * 100:.0f}% of the limit')
    assert ok and tilt < 8

    if args.render:
        render(model, data)


if __name__ == '__main__':
    main()
