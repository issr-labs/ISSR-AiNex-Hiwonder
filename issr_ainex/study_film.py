# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Parts of an ISSR study film: title, steps, a run with live graphs, many trials side by side, bars, results, limits.

Every part takes or returns 1920 x 1080 PIL pictures. `write(path, frames)` makes the film, `join(paths, out)` puts parts together.
"""
import os
import functools
import subprocess

import imageio_ffmpeg
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .arena import white_logo

W, H, FPS = 1920, 1080, 25
BACK, PANEL = (7, 11, 19), (13, 19, 30)
INK, DIM, FAINT = (238, 242, 248), (150, 160, 176), (52, 64, 84)
BLUE, GREEN, RED, AMBER = (62, 146, 245), (64, 200, 120), (236, 74, 74), (250, 178, 50)


@functools.lru_cache(None)  # without this every line of text searches the font folder again
def font(size, bold=False):
    for name in (('segoeuib.ttf', 'arialbd.ttf', 'DejaVuSans-Bold.ttf') if bold else ('segoeui.ttf', 'arial.ttf', 'DejaVuSans.ttf')):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default(size)


def text(draw, xy, words, size, colour=INK, bold=False, anchor='la'):
    draw.text(xy, words, font=font(size, bold), fill=colour, anchor=anchor)


def write(path, frames, crf=20):
    out = imageio_ffmpeg.write_frames(str(path), (W, H), fps=FPS, codec='libx264', quality=None, macro_block_size=8,
                                      output_params=['-crf', str(crf), '-preset', 'medium', '-threads', '2', '-g', '50'])
    out.send(None)
    n = 0
    for frame in frames:
        out.send(np.ascontiguousarray(np.asarray(frame.convert('RGB'))))
        n += 1
    out.close()
    return n


def join(paths, out):
    listing = str(out) + '.txt'
    with open(listing, 'w', encoding='utf8') as f:
        f.writelines(f"file '{os.path.abspath(p)}'\n".replace('\\', '/') for p in paths)
    subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), '-v', 'error', '-y', '-f', 'concat', '-safe', '0', '-i', listing,
                    '-c', 'copy', '-movflags', '+faststart', str(out)], check=True)
    os.remove(listing)


def sheet(title=None, under=None):
    """An empty dark card with the logo and a heading."""
    image = Image.new('RGB', (W, H), BACK)
    stamp(image, 165)
    draw = ImageDraw.Draw(image)
    if title:
        text(draw, (W / 2, 96), title, 54, bold=True, anchor='mm')
    if under:
        text(draw, (W / 2, 160), under, 28, DIM, anchor='mm')
    return image


_marks = {}


def stamp(image, width=190):
    """The ISSR logo in the top left corner."""
    mark = _marks.setdefault(width, white_logo(width))
    image.paste(mark, (36, 28), mark)


def hold(image, seconds):
    for _ in range(round(seconds * FPS)):
        yield image


def fade_in(image, seconds=.4, start=BACK):
    black, n = Image.new('RGB', image.size, start), max(1, round(seconds * FPS))
    for i in range(1, n + 1):
        yield Image.blend(black, image, i / n)


def title(picture, question, under, findings, seconds=7.0, logo=True):
    """The question over a picture; the findings [(words, colour)] appear one after the other."""
    base = picture.convert('RGB')
    shade = Image.new('L', (W, H))
    top = 660
    for y in range(top - 90, H):
        shade.paste(int(225 * min(1, (y - top + 90) / 130)), (0, y, W, y + 1))
    base.paste((3, 5, 9), (0, 0), shade)
    if logo:  # not where the wall already shows it
        stamp(base, 240)
    draw = ImageDraw.Draw(base)
    size = min(78, int(78 * 1740 / draw.textlength(question, font=font(78, True))))
    text(draw, (W / 2, 745), question, size, bold=True, anchor='mm')
    text(draw, (W / 2, 825), under, 36, (190, 198, 210), anchor='mm')
    yield from fade_in(base)
    yield from hold(base, 1.4)
    for i, (words, colour) in enumerate(findings):
        text(ImageDraw.Draw(base), (W / 2, 905 + 62 * i), words, 38, colour, bold=True, anchor='mm')
        yield from hold(base, 1.2)
    yield from hold(base, max(0, seconds - 1.8 - 1.2 * len(findings)))


def _wrap(draw, words, size, width):
    lines, line = [], ''
    for word in words.split():
        longer = f'{line} {word}'.strip()
        if draw.textlength(longer, font=font(size)) > width and line:
            lines.append(line)
            line = word
        else:
            line = longer
    return lines + [line]


def steps(heading, boxes, note, small, each=1.2, end=2.6):
    """Numbered boxes [(name, words, detail)] that appear in turn."""
    image = sheet(heading)
    n, gap, left = len(boxes), 34, 70
    wide = (W - 2 * left - gap * (n - 1)) / n
    yield from fade_in(image, .3)
    for i, (name, words, detail) in enumerate(boxes):
        draw = ImageDraw.Draw(image)
        x = left + i * (wide + gap)
        draw.rounded_rectangle((x, 330, x + wide, 660), 16, fill=PANEL, outline=BLUE, width=3)
        text(draw, (x + 24, 354), f'{i + 1}  {name}', 32, BLUE, bold=True)
        y = 420
        for line in _wrap(draw, words, 30, wide - 48):
            text(draw, (x + 24, y), line, 30)
            y += 40
        y += 14
        for line in _wrap(draw, detail, 24, wide - 48):
            text(draw, (x + 24, y), line, 24, DIM)
            y += 32
        if i:
            draw.polygon([(x - gap + 7, 483), (x - 7, 495), (x - gap + 7, 507)], fill=DIM)
        yield from hold(image, each)
    draw = ImageDraw.Draw(image)
    text(draw, (W / 2, 780), note, 38, AMBER, bold=True, anchor='mm')
    text(draw, (W / 2, 840), small, 28, DIM, anchor='mm')
    yield from hold(image, end)


def caption(image, words, under='', right=W):
    """Statement in a dark box at the bottom left, with a quieter line below it."""
    draw = ImageDraw.Draw(image, 'RGBA')
    for line, size, bold, colour, y in ((words, 38, True, INK, 944), (under, 27, False, (196, 204, 216), 1012)):
        if line:
            wide = draw.textlength(line, font=font(size, bold))
            draw.rounded_rectangle((36, y, 36 + wide + 40, y + size + 24), 10, fill=(0, 0, 0, 205))
            draw.text((56, y + 9), line, font=font(size, bold), fill=colour)


def chips(image, lines, right):
    """Small dark boxes at the top right: [(words, colour)]."""
    draw, y = ImageDraw.Draw(image, 'RGBA'), 36
    for words, colour in lines:
        wide = draw.textlength(words, font=font(30, True))
        draw.rounded_rectangle((right - wide - 32, y, right, y + 52), 9, fill=(0, 0, 0, 205))
        draw.text((right - wide - 16, y + 5), words, font=font(30, True), fill=colour)
        y += 62


class Graph:
    """A curve that is drawn as the film runs. The part still to come is faint. Above `limit` it turns red."""

    def __init__(self, box, name, t, values, unit, low, high, limit=None, limit_name='', digits=2):
        self.box, self.name, self.unit, self.limit, self.digits = box, name, unit, limit, digits
        x0, y0, x1, y1 = box
        self.t, self.v = np.asarray(t), np.asarray(values, float)
        px = x0 + 84 + (self.t - self.t[0]) / (self.t[-1] - self.t[0]) * (x1 - x0 - 108)
        self.line = lambda v: y1 - 26 - (np.clip(v, low, high) - low) / (high - low) * (y1 - y0 - 96)
        self.points = np.column_stack([px, self.line(np.nan_to_num(self.v, nan=low))])
        self.good = ~np.isnan(self.v)
        self.back = Image.new('RGB', (x1 - x0, y1 - y0), BACK)
        draw = ImageDraw.Draw(self.back)
        draw.rounded_rectangle((0, 0, x1 - x0 - 1, y1 - y0 - 1), 12, fill=PANEL)
        text(draw, (20, 12), name, 30, bold=True)
        for v in (low, high):
            y = self.line(v) - y0
            draw.line((84, y, x1 - x0 - 24, y), fill=FAINT, width=1)
            text(draw, (72, y), f'{v:g}', 22, DIM, anchor='rm')
        self._curve(draw, 0, len(self.t), (38, 66, 104), (110, 46, 52), 2, (-x0, -y0))
        if limit is not None:
            for sign in ((1, -1) if low < 0 else (1,)):
                y = self.line(sign * limit) - y0
                for x in range(84, x1 - x0 - 24, 18):
                    draw.line((x, y, x + 10, y), fill=(224, 228, 236), width=2)
            text(draw, (x1 - x0 - 26, self.line(limit) - y0 - 4), limit_name, 21, (206, 212, 222), anchor='rb')

    def _curve(self, draw, first, last, colour, over, width, shift=(0, 0)):
        for i in range(max(first, 2), last, 2):
            if self.good[i] and self.good[i - 2]:
                red = self.limit is not None and abs(self.v[i]) > self.limit
                draw.line([tuple(self.points[i - 2] + shift), tuple(self.points[i] + shift)], fill=over if red else colour, width=width)

    def paste(self, image, now):
        """now: index into the curve."""
        image.paste(self.back, self.box[:2])
        draw = ImageDraw.Draw(image)
        self._curve(draw, 0, now + 1, BLUE, RED, 4)
        words = 'not seen'
        if self.good[now]:
            x, y = self.points[now]
            draw.ellipse((x - 7, y - 7, x + 7, y + 7), fill=INK)
            words = f'now {self.v[now]:.{self.digits}f} {self.unit}'
        text(draw, (self.box[2] - 24, self.box[1] + 16), words, 25, (200, 208, 220), anchor='ra')


def bars(heading, under, values, names, unit, finding, high, seconds=6.0, colours=None, digits=2):
    """Upright bars that grow, then the finding."""
    n, left, foot, top = len(values), 130, 830, 250
    step = (W - 2 * left) / n
    for f in range(round(seconds * FPS)):
        image = sheet(heading, under)
        draw = ImageDraw.Draw(image)
        for k in range(5):
            y = foot - (foot - top) * k / 4
            draw.line((left, y, W - left, y), fill=FAINT if k else DIM, width=1)
            text(draw, (left - 14, y), f'{high * k / 4:g}', 24, DIM, anchor='rm')
        text(draw, (left - 14, top - 40), unit, 24, DIM, anchor='rm')
        done = 0
        for i, v in enumerate(values):
            grown = np.clip(f / FPS * 1.4 - i * .07, 0, 1)
            grown = grown * grown * (3 - 2 * grown)
            done += grown == 1
            x, y = left + (i + .5) * step, foot - (foot - top) * v / high * grown
            if grown > 0:
                draw.rounded_rectangle((x - step * .33, y, x + step * .33, foot), 5, fill=(colours or [BLUE] * n)[i])
            if grown == 1:
                text(draw, (x, y - 20), f'{v:.{digits}f}', 25, anchor='mm')
            text(draw, (x, foot + 26), str(names[i]), 24, DIM, anchor='mm')
        if done == n:
            text(draw, (W / 2, 960), finding, 40, GREEN, bold=True, anchor='mm')
        yield image


def results(heading, rows, seconds=7.0):
    """[(what, value, colour)] appearing line by line."""
    image = sheet(heading)
    step = min(92, 780 / len(rows))
    for i, (what, value, colour) in enumerate(rows):
        draw, y = ImageDraw.Draw(image), 240 + i * step
        text(draw, (W / 2 - 40, y), what, 34, DIM, anchor='rm')
        text(draw, (W / 2 + 40, y), value, 36, colour or INK, bold=True, anchor='lm')
        draw.line((330, y + step / 2, W - 330, y + step / 2), fill=(26, 34, 48), width=2)
        yield from hold(image, .35)
    yield from hold(image, max(0, seconds - .35 * len(rows)))


def notes(heading, lines, credit, seconds=8.0):
    image = sheet(heading)
    for i, line in enumerate(lines):
        text(ImageDraw.Draw(image), (W / 2, 280 + i * 84), line, 35, anchor='mm')
        yield from hold(image, .6)
    for i, line in enumerate(credit):
        text(ImageDraw.Draw(image), (W / 2, 900 + i * 46), line, 26, DIM, anchor='mm')
    yield from hold(image, max(1, seconds - .6 * len(lines)))


class Replay:
    """Pictures of recorded states: `shot(qpos, camera, size)`."""

    def __init__(self, model):
        self.model, self.data, self._made = model, mujoco.MjData(model), {}

    def shot(self, qpos, camera, size=(W, H), shadows=True):
        if size not in self._made:
            self._made[size] = mujoco.Renderer(self.model, size[1], size[0])
        renderer = self._made[size]
        self.data.qpos[:] = qpos
        mujoco.mj_forward(self.model, self.data)
        renderer.update_scene(self.data, camera)
        if not shadows:
            renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
        return Image.fromarray(renderer.render())


def camera(look_at, distance, azimuth, elevation):
    cam = mujoco.MjvCamera()
    cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = look_at, distance, azimuth, elevation
    return cam


def ruler(spec, x, y, top, step=.02, azimuth=0.0):
    """A thin upright scale in the scene: a mark every `step` metres, a long blue one every 0.1 m. For looking only."""
    box, turn = mujoco.mjtGeom.mjGEOM_BOX, [np.cos(np.radians(azimuth) / 2), 0, 0, np.sin(np.radians(azimuth) / 2)]
    look = dict(type=box, contype=0, conaffinity=0, group=1)
    spec.worldbody.add_geom(pos=[x, y, top / 2], size=[.002, .004, top / 2], rgba=[.85, .9, 1, 1], quat=turn, **look)
    for i in range(int(round(top / step)) + 1):
        long = i * step % .1 < 1e-6 or .1 - i * step % .1 < 1e-6
        spec.worldbody.add_geom(pos=[x, y, i * step + .001], size=[.0025, .03 if long else .014, .0012], quat=turn,
                                rgba=[.25, .6, 1, 1] if long else [.85, .9, 1, 1], **look)


def with_panel(picture, graphs, i, words, under, tags):
    """A 1280 x 1080 picture on the left, four graphs on the right, statement and tags on top."""
    image = Image.new('RGB', (W, H), BACK)
    image.paste(picture, (0, 0))
    stamp(image)
    for graph in graphs:
        graph.paste(image, i)
    chips(image, tags, 1256)
    caption(image, words, under)
    return image


def mosaic(heading, tiles, columns, top=130, bottom=110, foot=''):
    """Pictures side by side: tiles = [(picture, name, state, colour)], fitted to the page."""
    image = sheet()
    draw = ImageDraw.Draw(image)
    text(draw, (W / 2, 62), heading, 46, bold=True, anchor='mm')
    rows = -(-len(tiles) // columns)
    wide, high = (W - 20 * (columns + 1)) // columns, (H - top - bottom) // rows
    for n, (picture, name, state, colour) in enumerate(tiles):
        row = n // columns
        in_row = min(columns, len(tiles) - row * columns)
        left = (W - in_row * wide - (in_row - 1) * 20) // 2
        x, y = left + (n % columns) * (wide + 20), top + row * high
        image.paste(picture, (x + (wide - picture.width) // 2, y))
        if colour:
            draw.rectangle((x - 2, y - 2, x + wide + 1, y + picture.height + 1), outline=colour, width=4)
        text(draw, (x + 4, y + picture.height + 5), name, 25, (200, 208, 220))
        text(draw, (x + wide - 4, y + picture.height + 5), state, 25, colour or INK, bold=True, anchor='ra')
    if foot:
        text(draw, (W / 2, H - 45), foot, 36, INK, bold=True, anchor='mm')
    return image


def main(parts, module, heavy=()):
    """Command line of a film: film.py <out.mp4>, or film.py <picture.png> --still <part> <seconds>."""
    import sys
    from concurrent.futures import ProcessPoolExecutor
    from pathlib import Path
    out = Path(sys.argv[1])
    if '--still' in sys.argv:
        k = sys.argv.index('--still')
        for n, frame in enumerate(module[f'part_{sys.argv[k + 1]}']()):
            if n >= float(sys.argv[k + 2]) * FPS:
                break
        frame.save(out)
        return
    only = sys.argv[sys.argv.index('--only') + 1].split(',') if '--only' in sys.argv else parts
    paths = {p: out.with_name(f'{out.stem}-{p}.mp4') for p in parts}
    with ProcessPoolExecutor(2) as pool:
        jobs = {p: pool.submit(_part, module['__file__'], p, str(paths[p])) for p in sorted(only, key=lambda p: p not in heavy)}
        for p, job in jobs.items():
            print(f'{p}: {job.result():.1f} s', flush=True)
    join([paths[p] for p in parts], out)


def _part(file, part, path):
    import runpy
    return write(path, runpy.run_path(file)[f'part_{part}']()) / FPS
