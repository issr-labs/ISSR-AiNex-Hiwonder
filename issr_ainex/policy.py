# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Runs the AiNexGym walking policy (Apache-2.0, see third_party/ainexgym) in NumPy.

Observation, gait clock, reference swing, stance and gains follow AiNexGym's env.py and config.py.
"""
import math
from pathlib import Path

import numpy as np

WEIGHTS = Path(__file__).resolve().parents[1] / 'third_party' / 'ainexgym' / 'walk_v2_actor.npz'
LEGS = [f'{s}_{j}' for s in 'lr' for j in ('hip_yaw', 'hip_roll', 'hip_pitch', 'knee', 'ank_pitch', 'ank_roll')]
STANCE = np.array([0, 0, -.4, .8, .4, 0, 0, 0, .4, -.8, -.4, 0])
KP, KD, TORQUE = 30.0, 1.0, 4.0
RATE = 100  # Hz
LIMITS = {'vx': (-0.10, 0.25), 'vy': (-0.05, 0.05), 'yaw': (-0.5, 0.5)}  # commands seen in training
COMMAND_SCALE = np.array([2.0, 2.0, 0.25])


class WalkPolicy:
    """Leg targets from a velocity command. Call `act` 100 times per second."""

    def __init__(self, weights=WEIGHTS):
        w = np.load(weights)
        self.layers = [(w[f'w{i}'], w[f'b{i}']) for i in range(4)]
        self.reset()

    def reset(self):
        self.tick = 0
        self.last = np.zeros(12)
        self.frames = None

    def act(self, command, gyro, gravity, q, dq):
        """command: vx, vy (m/s), yaw rate (rad/s). gyro and gravity in the body frame. q, dq in LEGS order."""
        command = np.array([np.clip(c, *LIMITS[k]) for c, k in zip(command, ('vx', 'vy', 'yaw'))])
        s = math.sin(2 * math.pi * self.tick / RATE)
        c = math.cos(2 * math.pi * self.tick / RATE)
        still = np.linalg.norm(command) < 1e-6
        reference, stance = np.zeros(12), np.array([float(s >= 0), float(s < 0)])
        if abs(s) < 0.1 or still:
            stance[:] = 1
        else:
            left, right = min(s, 0.0), max(s, 0.0)
            reference[[2, 3, 4]] = .45 * left, -.3 * left, .15 * left
            reference[[8, 9, 10]] = .45 * right, -.3 * right, .15 * right
        offset = q - STANCE
        frame = np.concatenate([[s, c], command * COMMAND_SCALE, gyro * .25, gravity, offset, dq * .05,
                                offset - reference, stance, self.last]).astype(np.float32)
        self.frames = [frame] * 5 if self.frames is None else self.frames[1:] + [frame]
        x = np.concatenate(self.frames)
        for i, (w, b) in enumerate(self.layers):
            x = w @ x + b
            if i < 3:
                x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))
        self.last = np.clip(x, -4, 4).astype(float)
        self.tick += 1
        return self.last * .25 + STANCE
