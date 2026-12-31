# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""The model must reproduce Hiwonder's URDF, and the comparison must notice a model that does not.

    python -m pytest tests/test_urdf_match.py
"""
import importlib.util
from pathlib import Path

import pytest

FOLDER = Path(__file__).resolve().parents[1] / 'experiments' / '002-urdf-to-mujoco'
spec = importlib.util.spec_from_file_location('urdf_match', FOLDER / 'run.py')
check = importlib.util.module_from_spec(spec)
spec.loader.exec_module(check)
check.POSES = 200
TOLERANCE = 1e-8


@pytest.fixture
def pair():
    return check.import_urdf(FOLDER / 'ainex.urdf'), check.our_model()


def errors(result):
    return {f'{part}.{k}': v for part in ('links', 'joints', 'random_poses') for k, v in result[part]['largest_error'].items()}


def test_model_matches_urdf(pair):
    result = check.compare(*pair)
    assert result['same_links'] and result['same_joints']
    assert result['joints']['same_parent'] == 24
    assert max(errors(result).values()) < TOLERANCE


def test_imu_and_camera_match_urdf(pair):
    for part in check.fixed_frames(*pair).values():
        assert max(part.values()) < TOLERANCE


@pytest.mark.parametrize('change, seen_in', [
    ('mass', 'random_poses.gravity_torque_nm'),
    ('axis', 'random_poses.link_rotation_rad'),
    ('origin', 'random_poses.link_position_m'),
    ('inertia', 'random_poses.mass_matrix'),
])
def test_a_wrong_model_is_noticed(pair, change, seen_in):
    reference, model = pair
    body = model.body('l_knee_link').id
    if change == 'mass':
        model.body_mass[body] += 0.001
    elif change == 'axis':
        model.jnt_axis[model.joint('l_knee').id] *= -1
    elif change == 'origin':
        model.body_pos[body][2] += 0.0001
    else:
        model.body_inertia[body] *= 1.05
    assert errors(check.compare(reference, model))[seen_in] > 100 * TOLERANCE
