# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Puts an existing film between a question card and an answer card, in the look of the study films.

    python tools/frame_clip.py 004-walking            # clip.mp4 -> film.mp4 in the experiment's folder

Question and answer come from the README. The film in the middle is the unchanged clip.
"""
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import imageio_ffmpeg
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from issr_ainex import study_film as sf  # noqa: E402


def wrapped(draw, words, size, width):
    lines, line = [], ''
    for word in words.split():
        longer = f'{line} {word}'.strip()
        if draw.textlength(longer, font=sf.font(size, True)) > width and line:
            lines.append(line)
            line = word
        else:
            line = longer
    return lines + [line]


def card(question, small):
    image = sf.sheet()
    draw = ImageDraw.Draw(image)
    lines = wrapped(draw, question, 72, 1600)
    for i, line in enumerate(lines):
        sf.text(draw, (sf.W / 2, 500 - 46 * (len(lines) - 1) + 92 * i), line, 72, bold=True, anchor='mm')
    sf.text(draw, (sf.W / 2, 700), small, 34, sf.DIM, anchor='mm')
    return image


def answer_card(question, answer, credit):
    image = sf.sheet()
    draw = ImageDraw.Draw(image)
    sf.text(draw, (sf.W / 2, 190), question, 40, sf.DIM, bold=True, anchor='mm')
    lines = [part for sentence in re.split(r'(?<=[.!]) (?=[A-Z0-9])', answer) for part in wrapped(draw, sentence, 44, 1500) + ['']]
    y = 520 - 31 * (len(lines) - 1)
    first = True
    for line in lines:
        if line:
            sf.text(draw, (sf.W / 2, y), line, 44, sf.GREEN if first else sf.INK, bold=True, anchor='mm')
            y += 62
        else:
            first, y = False, y + 26
    sf.text(draw, (sf.W / 2, 1005), credit, 25, sf.DIM, anchor='mm')
    return image


def film(folder):
    md = (folder / 'README.md').read_text(encoding='utf-8')
    question = re.match(r'# \d+: (.+)', md).group(1)
    answer = ' '.join(re.search(r'## Answer\n\n(.+?)\n\n## ', md, re.S).group(1).split()).replace('**', '')
    answer = re.sub(r'\[([^\]]+)\]\([^)]*\)', r'\1', answer)
    answer = re.sub(r' \(95% interval:[^)]*\)', '', answer)
    small = 'Hiwonder AiNex, 2.35 kg, 24 joints, MuJoCo simulation'
    with tempfile.TemporaryDirectory() as tmp:
        first, last = Path(tmp) / 'first.png', Path(tmp) / 'last.png'
        picture = folder / 'poster.jpg'  # saved by the demo with AINEX_POSTER
        if picture.exists():
            image = Image.open(picture).resize((sf.W, sf.H), Image.LANCZOS)
            *_, image = sf.title(image, question, small, [], 1.8, logo=False)
            image.save(first)
        else:
            card(question, small).save(first)
        answer_card(question, answer, f'ISSR AiNex experiment {folder.name[:3]}. Physics by MuJoCo. issr.co.in').save(last)
        fit = (f'scale={sf.W}:{sf.H}:force_original_aspect_ratio=decrease,pad={sf.W}:{sf.H}:(ow-iw)/2:(oh-ih)/2:color=0x070b13,'
               f'setsar=1,fps={sf.FPS},format=yuv420p')
        subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), '-v', 'error', '-y', '-loop', '1', '-t', '2.6', '-i', str(first), '-i', str(folder / 'clip.mp4'),
                        '-loop', '1', '-t', '6.5', '-i', str(last), '-filter_complex',
                        f'[0:v]{fit},fade=in:0:8[a];[1:v]{fit}[b];[2:v]{fit},fade=in:0:8[c];[a][b][c]concat=n=3:v=1:a=0', '-c:v', 'libx264', '-crf', '23',
                        '-preset', 'veryfast', '-threads', '2', '-g', '50', '-movflags', '+faststart', str(folder / 'film.mp4')], check=True)


if __name__ == '__main__':
    for name in sys.argv[1:]:
        folder = ROOT / 'experiments' / name
        film(folder)
        print(name, flush=True)
