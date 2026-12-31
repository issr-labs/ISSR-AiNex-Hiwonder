# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""The ISSR arena: a ring of ISSR boards around a dark blue floor. Films and live windows use it as their set.

    robot = SimRobot(model=arena_model('model/scenes/flat.xml'))

The boards and the floor picture touch nothing, so the physics is that of the plain scene. The head camera does see them.
"""
import math
import os
import tempfile
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw

WHITE_LOGO = Path(__file__).resolve().parents[1] / 'assets' / 'issr-logo-white.png'
BLUE = (30, 136, 245)
TILE = 2.0  # m, the floor picture repeats at this distance
LIGHT, DARK = (0.80, 0.83, 0.88, 1), (0.17, 0.19, 0.23, 1)
LIGHT_PARTS = ('body_link', 'head_tilt_link', 'hip_pitch_link', 'knee_link', 'sho_roll_link', 'el_yaw_link')


def white_logo(width):
    mark = Image.open(WHITE_LOGO).convert('RGBA')
    return mark.resize((round(width), round(width * mark.height / mark.width)), Image.LANCZOS)


def _board(w=1536, h=640):
    """One wall board: ISSR logo on navy with a blue light line above and below."""
    board = Image.new('RGB', (w, h), (7, 22, 52))
    mark = white_logo(h * 0.62 * 695 / 380)
    board.paste(mark, ((w - mark.width) // 2, (h - mark.height) // 2), mark)
    draw = ImageDraw.Draw(board)
    draw.rectangle((0, 0, w, 14), fill=BLUE)
    draw.rectangle((0, h - 14, w, h), fill=BLUE)
    return board


def _floor(n, azimuth, squares_in=((37, 49, 82), (47, 61, 100)), lines=(84, 112, 176)):
    """Dark blue squares of 200 mm with thin light lines every metre and the ISSR logo, readable along `azimuth`."""
    squares = np.add.outer(np.arange(n) * 10 // n, np.arange(n) * 10 // n) % 2
    image = Image.fromarray(np.where(squares[..., None], *squares_in).astype(np.uint8))
    draw = ImageDraw.Draw(image)
    for k in (0, n // 2):
        draw.line((k, 0, k, n), fill=lines, width=4)
        draw.line((0, k, n, k), fill=lines, width=4)
    mark = white_logo(0.62 / TILE * n).rotate(azimuth - 90, expand=True, resample=Image.BICUBIC)
    alpha = mark.getchannel('A').point(lambda v: int(v * 0.75))
    image.paste(mark.convert('RGB'), (n // 4 - mark.width // 2, n // 4 - mark.height // 2), alpha)
    return image


def arena_model(scene, azimuth=140, radius=3.4, boards=11, height=0.80, size=(1920, 1080)):
    """The scene (a file or an MjSpec) inside the ISSR arena, compiled. azimuth: the main camera direction, for the logo on the floor."""
    spec = scene if isinstance(scene, mujoco.MjSpec) else mujoco.MjSpec.from_file(str(scene))
    for texture in spec.textures:
        if texture.type == mujoco.mjtTexture.mjTEXTURE_SKYBOX:
            texture.rgb1, texture.rgb2 = [0.045, 0.065, 0.11], [0.008, 0.012, 0.022]
    folder = tempfile.mkdtemp()
    path = os.path.join(folder, 'board.png')
    _board().save(path)
    spec.add_texture(name='board', type=mujoco.mjtTexture.mjTEXTURE_2D, file=path)
    material = spec.add_material(name='board', emission=0.75, specular=0, shininess=0)
    material.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = 'board'
    for i in range(boards):
        a = 2 * math.pi * (i + 0.5) / boards + math.radians(azimuth)
        x_axis, z_axis = [math.sin(a), -math.cos(a), 0], [-math.cos(a), -math.sin(a), 0]
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, np.column_stack([x_axis, [0, 0, 1], z_axis]).ravel())
        spec.worldbody.add_geom(
            type=mujoco.mjtGeom.mjGEOM_PLANE, pos=[radius * math.cos(a), radius * math.sin(a), height / 2 + 0.03],
            quat=quat, size=[height / 2 * 1536 / 640, height / 2, 0.05], material='board', contype=0, conaffinity=0)
    model = spec.compile()
    os.remove(path)
    os.rmdir(folder)
    model.vis.global_.offwidth, model.vis.global_.offheight = size
    dress(model, azimuth)
    return model


def compiled(scene):
    """The scene (a file or an MjSpec) as it is, or inside the arena when AINEX_ARENA is 1, as the demos set it."""
    if os.environ.get('AINEX_ARENA') == '1':
        return arena_model(scene)
    return scene.compile() if isinstance(scene, mujoco.MjSpec) else mujoco.MjModel.from_xml_path(str(scene))


def in_arena(model):
    return mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_MATERIAL, 'board') >= 0


def dress(model, azimuth=140):
    """Floor picture, light and robot colours."""
    texture = model.tex('floor')
    n = int(texture.width[0])
    # a black line needs a pale floor, for the robot's camera
    line = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_MATERIAL, 'line') >= 0
    floor = _floor(n, azimuth, ((128, 146, 184), (142, 160, 198))) if line else _floor(n, azimuth)
    # blue blocks need a grey floor, for the same reason
    blue = any('blue' in model.geom(g).name or 'blue' in model.body(model.geom_bodyid[g]).name for g in range(model.ngeom))
    if blue:
        floor = _floor(n, azimuth, ((40, 42, 47), (52, 54, 60)), (112, 116, 126))
    model.tex_data[texture.adr[0]:texture.adr[0] + n * n * 3] = np.asarray(floor).ravel()
    model.mat('floor').texrepeat[:] = 2 / TILE  # MuJoCo repeats a texture over 2 m
    model.mat('floor').reflectance = 0 if blue else 0.05 if line else 0.22
    model.mat('dark').rgba = DARK
    for g in range(model.ngeom):
        if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and model.geom_group[g] == 2:
            name = model.mesh(model.geom_dataid[g]).name
            if name.endswith(LIGHT_PARTS):
                model.geom_matid[g], model.geom_rgba[g] = -1, LIGHT
    model.vis.headlight.diffuse[:], model.vis.headlight.ambient[:] = 0.42, 0.42
    model.vis.headlight.specular[:] = 0.05
    model.vis.rgba.haze[:] = 0.02, 0.03, 0.055, 1
    model.vis.quality.shadowsize, model.vis.quality.offsamples = 4096, 4
    model.vis.map.shadowclip, model.vis.map.shadowscale = 1.0, 1.0
    model.vis.map.zfar = max(model.vis.map.zfar, 40)
    model.light_diffuse[:], model.light_specular[:] = 0.62, 0.15
    for i in range(model.nlight):
        model.light_type[i] = mujoco.mjtLightType.mjLIGHT_SPOT
        model.light_pos[i], model.light_dir[i] = (1.2, -1.2, 3.5), (-0.32, 0.32, -0.9)
        model.light_cutoff[i], model.light_exponent[i] = 60, 1
        model.light_mode[i] = mujoco.mjtCamLight.mjCAMLIGHT_TRACKCOM
        model.light_bodyid[i], model.light_targetbodyid[i] = 0, -1
