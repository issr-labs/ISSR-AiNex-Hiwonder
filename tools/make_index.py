# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Writes the list of experiments into README.md and experiments/README.md, from each experiment's question and answer.

    python tools/make_index.py            # also makes missing pictures (docs/images/experiments/NNN.jpg)
    python tools/make_index.py --pictures # makes all pictures again
"""
import re
import subprocess
import sys
from pathlib import Path

import imageio_ffmpeg

ROOT = Path(__file__).resolve().parents[1]
GROUPS = [('Movement', '004 005 006 013 014 015 016 001'), ('Seeing', '007 008 009'), ('Hands', '010 011 012'),
          ('Build and program your own', '017 003 002')]
AT = {'004': 6, '005': 5, '006': 40, '008': 26, '010': 9, '011': 12, '012': 10, '013': 22, '014': 30, '015': 22, '016': 20, '001': 1}  # s into the film
BEGIN, END = '<!-- experiments: made by tools/make_index.py -->', '<!-- end of experiments -->'


def first(answer):
    parts = re.split(r'(?<=[.!?]) (?=[A-Z0-9])', answer)
    return parts[0] if len(parts[0]) > 24 or len(parts) == 1 else ' '.join(parts[:2])


def main():
    pictures = ROOT / 'docs' / 'images' / 'experiments'
    pictures.mkdir(parents=True, exist_ok=True)
    found = {}
    for folder in sorted((ROOT / 'experiments').glob('[0-9][0-9][0-9]-*')):
        md = (folder / 'README.md').read_text(encoding='utf-8') if (folder / 'README.md').exists() else ''
        title, answer = re.match(r'# \d+: (.+)', md), re.search(r'## Answer\n\n(.+?)\n\n## ', md, re.S)
        if not title or not answer:
            print('no question and answer yet:', folder.name)
            continue
        number = folder.name[:3]
        picture, clip = pictures / f'{number}.jpg', folder / 'clip.mp4'
        if clip.exists() and ('--pictures' in sys.argv or not picture.exists()):
            subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), '-v', 'error', '-y', '-ss', str(AT.get(number, 5)), '-i', str(clip), '-frames:v', '1',
                            '-vf', 'scale=640:360:force_original_aspect_ratio=increase,crop=640:360', '-q:v', '4', str(picture)], check=False)
        found[number] = folder.name, title.group(1), ' '.join(answer.group(1).split()), picture.exists()
    front, inner = [BEGIN, ''], [BEGIN, '']
    for heading, numbers in GROUPS:
        numbers = [n for n in numbers.split() if n in found]
        front += [f'### {heading}', '', '<table>']
        inner += [f'### {heading}', '', '| No. | Question | Answer |', '|---|---|---|']
        for i in range(0, len(numbers), 2):
            front.append('<tr>')
            for n in numbers[i:i + 2]:
                name, question, answer, has = found[n]
                image = f'<img src="docs/images/experiments/{n}.jpg" width="400" alt="{question}"><br>' if has else ''
                front.append(f'<td width="50%" valign="top"><a href="experiments/{name}/">{image}<b>{question}</b></a><br>{first(answer)}</td>')
            front.append('</tr>')
        front += ['</table>', '']
        for n in numbers:
            name, question, answer, _ = found[n]
            inner.append(f'| [{n}]({name}/) | [{question}]({name}/) | {first(answer)} |')
        inner.append('')
    for path, lines in ((ROOT / 'README.md', front), (ROOT / 'experiments' / 'README.md', inner)):
        text = path.read_text(encoding='utf-8')
        block = '\n'.join(lines + [END])
        if BEGIN in text:
            text = text[:text.index(BEGIN)] + block + text[text.index(END) + len(END):]
        else:  # first time: in place of the old table
            start = text.index('| No. | Experiment | Result |')
            stop = re.search(r'\n(?!\|)', text[start:])
            text = text[:start] + block + '\n' + text[start + (stop.start() if stop else len(text)):]
        path.write_text(text, encoding='utf-8', newline='\n')
    print(len(found), 'experiments listed')


main()
