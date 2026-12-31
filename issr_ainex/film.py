# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Films an experiment, or shows it live in the MuJoCo viewer.

    with Film('demo.mp4', robot) as film:    # records while the robot steps
        film.caption = 'Walk to the ball'
        robot.walk(0.15); robot.advance(3)

    live(robot, script)                      # script(robot) runs at real speed in the viewer
"""
import os
import sys
import time
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from . import arena
from .policy import RATE

LOGO = Path(__file__).resolve().parents[1] / 'assets' / 'issr-lockup.png'
SIZE = (1280, 720)


def _font(size):
    for name in ('segoeui.ttf', 'arial.ttf', 'DejaVuSans.ttf'):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default(size)


def logo(width):
    """The ISSR logo on a white plate, `width` pixels wide. On every film and every live window."""
    mark = Image.open(LOGO).convert('RGBA')
    pad = round(width * 0.05)
    mark = mark.resize((width - 2 * pad, round((width - 2 * pad) * mark.height / mark.width)), Image.LANCZOS)
    plate = Image.new('RGB', (width, mark.height + 2 * pad), 'white')
    plate.paste(mark, (pad, pad), mark)
    return plate


TILE = 2.0  # m, the ISSR wordmark repeats on the floor at this distance


def floor_logo(model, azimuth, at, width=0.80):
    """Paint the ISSR wordmark on the floor, readable from a camera that looks along `azimuth` (degrees).

    at: x and y of one wordmark, metres. Films and live windows only; the trials use the plain floor.
    """
    try:
        tex = model.tex('floor')
    except KeyError:
        return
    n = int(tex.width[0])
    if n < 1000:
        return
    squares = np.add.outer(np.arange(n) * 10 // n, np.arange(n) * 10 // n) % 2  # 200 mm squares
    image = Image.fromarray(np.where(squares[..., None], (199, 204, 212), (219, 222, 227)).astype(np.uint8))
    mark = Image.open(LOGO).convert('L').crop((20, 24, 260, 88))  # the word ISSR
    size = round(width / TILE * n)
    mark = mark.resize((size, round(size * mark.height / mark.width)), Image.LANCZOS).point(lambda v: 255 - v)
    mark = mark.rotate(azimuth - 90, expand=True, resample=Image.BICUBIC)
    # the pattern repeats, so a wordmark that crosses the edge of the tile continues on the other side
    x, y = round((at[0] / TILE + .5) * n) % n, round((.5 - at[1] / TILE) * n) % n
    layer = Image.new('L', (n, n))
    for dx in (-n, 0, n):
        for dy in (-n, 0, n):
            layer.paste(mark, (x + dx - mark.width // 2, y + dy - mark.height // 2), mark)
    image.paste((60, 78, 120), (0, 0), layer.point(lambda v: int(v * 0.8)))
    model.tex_data[tex.adr[0]:tex.adr[0] + n * n * 3] = np.asarray(image).ravel()
    model.mat('floor').texrepeat[:] = 2 / TILE  # MuJoCo repeats a texture over 2 m


def stage(model, azimuth=140, logo_at=None):
    """Look of every film and live demo: lighter robot, cheap clean shadows, ISSR on the floor. Physics is untouched."""
    if arena.in_arena(model):
        arena.dress(model, azimuth)
        return
    if logo_at is None:  # between the robot's start and the camera
        logo_at = -0.30 * np.cos(np.radians(azimuth)), -0.30 * np.sin(np.radians(azimuth))
    floor_logo(model, azimuth, logo_at)
    for name, value in {'dark': (0.30, 0.33, 0.38, 1)}.items():
        model.mat(name).rgba = value
    model.mat_reflectance[:] = 0
    model.vis.headlight.diffuse[:], model.vis.headlight.ambient[:] = 0.5, 0.4
    model.light_diffuse[:], model.light_specular[:] = 0.46, 0
    model.vis.quality.shadowsize = 4096
    model.vis.map.shadowclip = 1.0
    model.vis.map.shadowscale = 1.0
    for i in range(model.nlight):
        model.light_type[i] = mujoco.mjtLightType.mjLIGHT_SPOT
        model.light_pos[i] = 1.2, -1.2, 3.5
        model.light_dir[i] = -0.32, 0.32, -0.9
        model.light_cutoff[i], model.light_exponent[i] = 60, 1
        model.light_mode[i] = mujoco.mjtCamLight.mjCAMLIGHT_TRACKCOM
        model.light_bodyid[i] = 0
        model.light_targetbodyid[i] = -1


def follow_camera(robot, distance=1.25, azimuth=140, elevation=-18):
    cam = mujoco.MjvCamera()
    cam.distance, cam.azimuth, cam.elevation = distance, azimuth, elevation
    cam.lookat[:] = robot.position
    return cam


class Film:
    """H.264 film with a caption, the ISSR watermark and an optional picture from the head camera."""

    def __init__(self, path, robot, fps=25, camera=None, head_view=False, size=None, logo_at=None):
        import imageio_ffmpeg
        self.arena = arena.in_arena(robot.model)
        size = size or ((1920, 1080) if self.arena else SIZE)
        self.poster = os.environ.get('AINEX_POSTER')  # 'picture.png,8': also saves the picture at 8 s, without captions
        self.robot, self.fps, self.head_view, self.size = robot, fps, head_view, size
        self.follow = camera is None
        self.camera = follow_camera(robot) if camera is None else camera
        self.caption = ''
        self.overlay = None  # function(head camera image) -> image, to draw detections
        robot.model.vis.global_.offwidth, robot.model.vis.global_.offheight = size
        stage(robot.model, self.camera.azimuth, logo_at)
        self.logo_at, self.renderer = logo_at, None  # made at the first frame, when the camera angle is known
        self.writer = imageio_ffmpeg.write_frames(
            str(path), size, fps=fps, codec='libx264', quality=None, macro_block_size=8,
            output_params=['-crf', '23', '-preset', 'veryfast', '-movflags', '+faststart'])
        self.writer.send(None)
        self.logo, self.font = logo(round(size[0] * 0.22)), _font(26)
        self.count, self.every = 0, RATE // fps

    def __enter__(self):
        self._previous = self.robot.on_step
        self.robot.on_step = self._step
        return self

    def __exit__(self, *_):
        self.robot.on_step = self._previous
        self.writer.close()
        if self.renderer:
            self.renderer.close()

    def _step(self, robot):
        if self._previous:
            self._previous(robot)
        self.count += 1
        if self.count % self.every == 0:
            self.frame()

    def frame(self):
        if self.follow:
            self.camera.lookat[:] += 0.08 * (self.robot.position - self.camera.lookat)
        if self.renderer is None:
            stage(self.robot.model, self.camera.azimuth, self.logo_at)
            self.renderer = mujoco.Renderer(self.robot.model, self.size[1], self.size[0])
        self.renderer.update_scene(self.robot.data, self.camera)
        image = Image.fromarray(self.renderer.render())
        w, h = self.size
        if self.poster:
            name, at = self.poster.rsplit(',', 1)
            if self.count >= float(at) * RATE:
                image.save(name)
                self.poster = None
        if self.arena:
            self._arena_frame(image)
            return
        if self.head_view:
            head = self.robot.camera(width=320, height=240)
            if self.overlay:
                head = self.overlay(head)
            image.paste(Image.fromarray(np.asarray(head)), (w - 336, h - 256))
        image.paste(self.logo, (w - self.logo.width - 16, 16))
        if self.caption:
            draw = ImageDraw.Draw(image)
            box = draw.textbbox((24, 20), self.caption, font=self.font)
            draw.rectangle((box[0] - 10, box[1] - 8, box[2] + 10, box[3] + 8), fill=(11, 21, 48))
            draw.text((24, 20), self.caption, font=self.font, fill='white')
        self.writer.send(np.ascontiguousarray(image))


    def _arena_frame(self, image):
        from . import study_film as sf
        w, h = self.size
        if self.head_view:
            head = self.robot.camera(width=320, height=240)
            if self.overlay:
                head = self.overlay(head)
            head = Image.fromarray(np.asarray(head)).resize((560, 420), Image.BICUBIC)
            x, y = w - 560 - 36, h - 420 - 36
            draw = ImageDraw.Draw(image)
            draw.rounded_rectangle((x - 8, y - 58, x + 567, y + 427), 10, fill=(7, 11, 19))
            sf.text(draw, (x + 6, y - 48), 'What the robot sees', 28, bold=True)
            image.paste(head, (x, y))
        if self.caption:
            words, under = self.caption, ''
            if self.head_view and ImageDraw.Draw(image).textlength(words, font=sf.font(38, True)) > w - 560 - 150:
                words, _, under = words.partition(': ')  # two lines, clear of the head camera
                under = under[:1].upper() + under[1:]
            sf.caption(image, words, under)
        self.writer.send(np.ascontiguousarray(image))


_caption = ['']


def say(text):
    """Caption of the live window, also printed."""
    print(text, flush=True)
    _caption[0] = text


def live(robot, script, camera=None, follow=True, head_view=False, overlay=None, logo_at=None):
    """Run script(robot) at real speed in the MuJoCo viewer. Close the window to stop.

    say('...') in the script puts a caption in the window. head_view shows the picture of the head camera, passed through
    overlay(image) if given.

    With AINEX_REHEARSE=20 set, it closes itself after 20 s of wall time and prints how close to real speed it ran.
    """
    import mujoco.viewer

    rehearse = float(os.environ.get('AINEX_REHEARSE', 0))

    class Closed(Exception):
        pass

    cam = camera or follow_camera(robot)
    stage(robot.model, cam.azimuth, logo_at)
    in_arena = arena.in_arena(robot.model)
    if in_arena:
        robot.model.vis.quality.shadowsize = 1024  # nearer to real speed
    _caption[0] = ''
    with mujoco.viewer.launch_passive(robot.model, robot.data, show_left_ui=False, show_right_ui=False) as viewer:
        viewer.cam.lookat[:] = cam.lookat
        viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = cam.distance, cam.azimuth, cam.elevation
        clock = {'next': time.perf_counter(), 'n': 0}
        began, slowest = time.perf_counter(), 0.0
        shown, corner = None, []

        def decorate():  # logo, caption and head camera
            nonlocal shown, corner
            window = viewer.viewport
            if window is None or window.width < 200:
                return
            now = window.width, window.height, _caption[0]
            if now != shown and not in_arena:  # the wall shows the logo
                plate = np.asarray(logo(max(180, round(window.width * 0.055) * 4)))
                h, w = plate.shape[:2]
                corner = [(mujoco.MjrRect(window.width - w - 16, window.height - h - 16, w, h), plate)]
            if now != shown:
                viewer.set_texts((mujoco.mjtFontScale.mjFONTSCALE_200, mujoco.mjtGridPos.mjGRID_TOPLEFT, _caption[0], ''))
            if head_view:
                head = robot.camera(width=320, height=240)
                head = np.ascontiguousarray(overlay(head) if overlay else head)
                viewer.set_images(corner + [(mujoco.MjrRect(window.width - 336, 16, 320, 240), head)])
            elif now != shown:
                viewer.set_images(corner)
            shown = now

        def tick(r):
            nonlocal slowest
            if not viewer.is_running() or (rehearse and time.perf_counter() - began > rehearse):
                raise Closed
            clock['n'] += 1
            if clock['n'] % 4 == 0:
                if clock['n'] % 12 == 0:
                    decorate()
                if follow:
                    viewer.cam.lookat[:] += 0.12 * (r.position - viewer.cam.lookat)
                viewer.sync()
            clock['next'] += 1 / RATE
            wait = clock['next'] - time.perf_counter()
            slowest = max(slowest, -wait)
            if wait > 0:
                time.sleep(wait)
            elif wait < -0.5:
                clock['next'] = time.perf_counter()

        robot.on_step = tick
        try:
            script(robot)
            while viewer.is_running():
                robot.step()
        except Closed:
            pass
        finally:
            robot.on_step = None
            if rehearse:
                wall = time.perf_counter() - began
                print(f'rehearsal: {clock["n"] / RATE / wall:.0%} of real speed over {wall:.0f} s, '
                      f'largest delay {slowest * 1000:.0f} ms, fallen: {bool(robot.fallen)}')
            sys.stdout.flush()
            if sys.exc_info()[0] is None:
                os._exit(0)  # the viewer and the head camera cannot always be taken down together: leave at once
