# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Experiment 001: the largest short push the standing model survives. Writes results.json."""
import json
import sys
from pathlib import Path

import mujoco

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import issr_ainex  # noqa: E402

STEP = 0.5  # newtons
# name: (axis, direction of the force); +x is forward, +y is left
PUSHES = {'front': (0, -1), 'back': (0, 1), 'left': (1, -1), 'right': (1, 1)}


def survives(model, data, axis, force):
    return issr_ainex.stand(model, data, seconds=4.0, push=force, push_axis=axis)[0]


def main():
    model, data = issr_ainex.load()
    results = {'mujoco': mujoco.__version__, 'push_seconds': 0.1, 'step_newtons': STEP, 'survives_newtons': {}}
    for name, (axis, direction) in PUSHES.items():
        force = 0.0
        while force < 100 and survives(model, data, axis, direction * (force + STEP)):
            force += STEP
        results['survives_newtons'][name] = force
        print(f'push from the {name}: survives {force:.1f} N, falls at {force + STEP:.1f} N')
    Path(__file__).with_name('results.json').write_text(json.dumps(results, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
