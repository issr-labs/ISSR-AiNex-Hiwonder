# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Shared code for ISSR experiments on the Hiwonder AiNex."""
import math
from pathlib import Path

import mujoco
import numpy as np

__version__ = '0.1.0'

ROOT = Path(__file__).resolve().parents[1]
SCENE = ROOT / 'model' / 'scene.xml'
FALLEN_TILT = 45.0  # degrees


def load():
    """Return (model, data) with the robot in its standing pose on a flat floor."""
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    reset(model, data)
    return model, data


def reset(model, data):
    """Put the robot back in its standing pose."""
    mujoco.mj_resetDataKeyframe(model, data, model.key('stand').id)
    mujoco.mj_forward(model, data)


def tilt_degrees(data):
    """Angle of the body from upright."""
    up = data.body('body_link').xmat.reshape(3, 3)[:, 2]
    return math.degrees(math.acos(max(-1.0, min(1.0, up[2]))))


def stand(model, data, seconds=10.0, push=0.0, push_axis=0):
    """Hold the standing pose, with an optional force on the body for 0.1 s after 1 s.

    Returns (stayed up, worst tilt in degrees, peak servo load after 1 s as a part of the limit).
    """
    reset(model, data)
    body = model.body('body_link').id
    limit = model.actuator_forcerange[:, 1]
    worst_tilt, peak_load = 0.0, 0.0
    while data.time < seconds:
        data.xfrc_applied[body, :] = 0
        if push and 1.0 <= data.time < 1.1:
            data.xfrc_applied[body, push_axis] = push
        mujoco.mj_step(model, data)
        tilt = tilt_degrees(data)
        worst_tilt = max(worst_tilt, tilt)
        if data.time > 1.0:
            peak_load = max(peak_load, float(np.max(np.abs(data.actuator_force) / limit)))
        if tilt > FALLEN_TILT:
            return False, worst_tilt, peak_load
    return True, worst_tilt, peak_load
