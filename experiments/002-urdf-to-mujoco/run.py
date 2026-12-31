# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Experiment 002: does model/ainex.xml reproduce Hiwonder's URDF?

    python experiments/002-urdf-to-mujoco/run.py                      # all checks, writes results.json
    python experiments/002-urdf-to-mujoco/run.py --source <checkout>  # also compares the mesh files
    python experiments/002-urdf-to-mujoco/run.py --also other.urdf    # also compares a second URDF

The reference is MuJoCo's own URDF import of ainex.urdf. It shares no parsing code with
tools/build_ainex.py. ainex.urdf was expanded from Hiwonder's xacro files by the ROS xacro tool.
"""
import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT))
from issr_ainex.servos import SERVOS, reach  # noqa: E402

MESHES = ROOT / 'model' / 'meshes'
SEED, POSES = 1, 2000


def import_urdf(path, edit=None):
    """MuJoCo's own reading of a URDF, with the robot free to move. Keeps every link."""
    compiler = (f'<mujoco><compiler meshdir="{MESHES.as_posix()}" strippath="true" balanceinertia="false" '
                'fusestatic="false" discardvisual="false"/></mujoco></robot>')
    text = Path(path).read_text(encoding='utf-8').replace('</robot>', compiler)
    spec = mujoco.MjSpec.from_string(text)
    spec.body('base_link').add_freejoint()
    if edit:
        edit(spec)
    return spec.compile()


def our_model():
    return mujoco.MjModel.from_xml_path(str(ROOT / 'model' / 'ainex.xml'))


def names(model):
    """Moving links and hinge joints."""
    joints = [model.joint(j).name for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE]
    links = ['body_link'] + [model.body(model.jnt_bodyid[model.joint(n).id]).name for n in joints]
    return links, joints


def matrix(quat):
    out = np.zeros(9)
    mujoco.mju_quat2Mat(out, np.asarray(quat, float))
    return out.reshape(3, 3)


def link_values(model, name):
    b = model.body(name).id
    r = matrix(model.body_iquat[b])
    return float(model.body_mass[b]), model.body_ipos[b].copy(), r @ np.diag(model.body_inertia[b]) @ r.T


def joint_values(model, name):
    j = model.joint(name).id
    b = model.jnt_bodyid[j]
    return (model.body(model.body_parentid[b]).name, model.jnt_axis[j].copy(), model.body_pos[b].copy(),
            matrix(model.body_quat[b]), model.jnt_range[j].copy())


def dofs(model, joints):
    root = next(j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE)
    v = model.jnt_dofadr[root]
    return np.array([*range(v, v + 6), *(model.jnt_dofadr[model.joint(n).id] for n in joints)])


def set_pose(model, data, joints, root, angles):
    free = next(j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE)
    a = model.jnt_qposadr[free]
    data.qpos[a:a + 7] = root
    data.qpos[[model.jnt_qposadr[model.joint(n).id] for n in joints]] = angles


def angle_between(a, b):
    """Rotation angle between two matrices, accurate for small angles."""
    return 2 * math.asin(min(1.0, np.linalg.norm(a - b) / math.sqrt(8)))


def compare(reference, model, limits=True):
    links, joints = names(reference)
    ours = names(model)
    out = {'same_links': set(links) == set(ours[0]), 'same_joints': set(joints) == set(ours[1])}

    worst = dict.fromkeys(('mass_kg', 'centre_of_mass_m', 'inertia_kg_m2', 'inertia_relative'), 0.0)
    for name in links:
        (m0, c0, i0), (m1, c1, i1) = link_values(reference, name), link_values(model, name)
        worst['mass_kg'] = max(worst['mass_kg'], abs(m0 - m1))
        worst['centre_of_mass_m'] = max(worst['centre_of_mass_m'], float(np.linalg.norm(c0 - c1)))
        worst['inertia_kg_m2'] = max(worst['inertia_kg_m2'], float(np.abs(i0 - i1).max()))
        worst['inertia_relative'] = max(worst['inertia_relative'], float(np.linalg.norm(i0 - i1) / np.linalg.norm(i0)))
    out['links'] = {'compared': len(links), 'total_mass_reference_kg': sum(link_values(reference, n)[0] for n in links),
                    'total_mass_model_kg': sum(link_values(model, n)[0] for n in links), 'largest_error': worst}

    worst = dict.fromkeys(('axis', 'origin_m', 'frame_rad', 'limit_rad'), 0.0)
    parents = 0
    for name in joints:
        (p0, a0, x0, r0, l0), (p1, a1, x1, r1, l1) = joint_values(reference, name), joint_values(model, name)
        parents += p0 == p1
        worst['axis'] = max(worst['axis'], float(np.linalg.norm(a0 - a1)))
        worst['origin_m'] = max(worst['origin_m'], float(np.linalg.norm(x0 - x1)))
        worst['frame_rad'] = max(worst['frame_rad'], angle_between(r0, r1))
        worst['limit_rad'] = max(worst['limit_rad'], float(np.abs(l0 - l1).max()))
    if not limits:
        del worst['limit_rad']
    out['joints'] = {'compared': len(joints), 'same_parent': parents, 'largest_error': worst}

    # Whole robot, in random poses of the body and all joints. Added servo inertia is left out here:
    # it is not in the URDF.
    rng = np.random.default_rng(SEED)
    pair = [(m, mujoco.MjData(m), dofs(m, joints), [m.body(n).id for n in links]) for m in (reference, model)]
    saved = [(m.dof_armature.copy(), m.dof_damping.copy()) for m, *_ in pair]
    for m, *_ in pair:
        m.dof_armature[:] = 0
    low, high = np.array([reference.jnt_range[reference.joint(n).id] for n in joints]).T
    worst = dict.fromkeys(('link_position_m', 'link_rotation_rad', 'mass_matrix', 'mass_matrix_relative',
                           'gravity_torque_nm', 'velocity_torque_nm'), 0.0)
    largest_gravity = 0.0
    for _ in range(POSES):
        quat = rng.normal(size=4)
        root = [*rng.uniform(-1, 1, 3), *(quat / np.linalg.norm(quat))]
        angles, speeds = rng.uniform(low, high), rng.uniform(-5, 5, 6 + len(joints))
        got = []
        for m, d, v, b in pair:
            set_pose(m, d, joints, root, angles)
            d.qvel[:] = 0
            mujoco.mj_forward(m, d)
            full = np.zeros((m.nv, m.nv))
            mujoco.mj_fullM(m, d, full)
            still = d.qfrc_bias[v].copy()
            d.qvel[v] = speeds
            mujoco.mj_forward(m, d)
            got.append((d.xpos[b].copy(), d.xmat[b].reshape(-1, 3, 3).copy(), full[np.ix_(v, v)], still,
                        d.qfrc_bias[v].copy()))
        (x0, r0, m0, g0, c0), (x1, r1, m1, g1, c1) = got
        worst['link_position_m'] = max(worst['link_position_m'], float(np.linalg.norm(x0 - x1, axis=1).max()))
        worst['link_rotation_rad'] = max(worst['link_rotation_rad'], max(map(angle_between, r0, r1)))
        worst['mass_matrix'] = max(worst['mass_matrix'], float(np.abs(m0 - m1).max()))
        worst['mass_matrix_relative'] = max(worst['mass_matrix_relative'], float(np.linalg.norm(m0 - m1) / np.linalg.norm(m0)))
        worst['gravity_torque_nm'] = max(worst['gravity_torque_nm'], float(np.abs(g0 - g1)[6:].max()))
        worst['velocity_torque_nm'] = max(worst['velocity_torque_nm'], float(np.abs(c0 - c1)[6:].max()))
        largest_gravity = max(largest_gravity, float(np.abs(g0[6:]).max()))
    for (m, *_), (armature, damping) in zip(pair, saved):
        m.dof_armature[:], m.dof_damping[:] = armature, damping
    out['random_poses'] = {'poses': POSES, 'seed': SEED, 'largest_error': worst,
                           'largest_gravity_torque_nm': largest_gravity}
    return out


def fixed_frames(reference, model):
    """The IMU and the camera at zero joint angles. Our camera rides on the head, the URDF's on the body."""
    out = {}
    datas = []
    for m in (reference, model):
        d = mujoco.MjData(m)
        d.qpos[:] = 0
        d.qpos[3] = 1
        mujoco.mj_forward(m, d)
        datas.append(d)
    ref, ours = datas
    imu, cam = ref.body('imu_link'), ref.body('camera_link')
    out['imu'] = {'position_m': float(np.linalg.norm(imu.xpos - ours.site('imu').xpos)),
                  'rotation_rad': angle_between(imu.xmat.reshape(3, 3), ours.site('imu').xmat.reshape(3, 3))}
    looks = -ours.camera('head_camera').xmat.reshape(3, 3)[:, 2]
    forward = cam.xmat.reshape(3, 3)[:, 0]
    out['camera'] = {'position_m': float(np.linalg.norm(cam.xpos - ours.camera('head_camera').xpos)),
                     'direction_rad': float(np.linalg.norm(looks - forward))}
    return out


def symmetry(reference):
    """How far the left half of Hiwonder's description is from a mirror image of the right half."""
    mirror = np.diag([1.0, -1.0, 1.0])
    rows = {}
    links, joints = names(reference)
    for name in links:
        if not name.startswith('l_'):
            continue
        (m0, c0, i0), (m1, c1, i1) = link_values(reference, name), link_values(reference, 'r' + name[1:])
        rows[name[2:-5]] = {'mass_left_kg': m0, 'mass_right_kg': m1,
                            'centre_of_mass_difference_mm': 1000 * float(np.linalg.norm(c0 - mirror @ c1)),
                            'inertia_difference_relative': float(np.linalg.norm(i0 - mirror @ i1 @ mirror) / np.linalg.norm(i0))}
    for name in joints:
        if not name.startswith('l_'):
            continue
        left, right = joint_values(reference, name), joint_values(reference, 'r' + name[1:])
        # A rotation axis is mirrored as -M a. +1: the same angle moves both sides as mirror images.
        sign = float(np.dot(left[1], -mirror @ right[1]))
        rows[name[2:]].update({'origin_difference_mm': 1000 * float(np.linalg.norm(left[2] - mirror @ right[2])),
                               'right_angle_for_mirrored_pose': f'{sign:+.0f} x left'})
    return rows


def mirrored_poses(reference, poses=500):
    """Pose the left side, give the right side the angles found by `symmetry`, and measure the mirror error."""
    links, joints = names(reference)
    rows = symmetry(reference)
    data, rng = mujoco.MjData(reference), np.random.default_rng(SEED)
    left = [n for n in joints if n.startswith('l_')]
    worst = 0.0
    for _ in range(poses):
        pose = dict.fromkeys(joints, 0.0)
        for name in left:
            pose[name] = rng.uniform(-1.5, 1.5)
            pose['r' + name[1:]] = pose[name] * float(rows[name[2:]]['right_angle_for_mirrored_pose'].split()[0])
        set_pose(reference, data, joints, [0, 0, 0, 1, 0, 0, 0], [pose[n] for n in joints])
        mujoco.mj_forward(reference, data)
        for name in links:
            if name.startswith('l_'):
                a, b = data.body(name).xpos, data.body('r' + name[1:]).xpos * [1, -1, 1]
                worst = max(worst, float(np.linalg.norm(a - b)))
    return {'poses': poses, 'largest_mirror_error_mm': 1000 * worst}


def usable_ranges(reference):
    rows = {}
    for name in SERVOS:
        low, high = map(float, reference.jnt_range[reference.joint(name).id])
        s_low, s_high = reach(name)
        a, b = max(low, s_low), min(high, s_high)
        rows[name] = {'urdf': [low, high], 'servo': [round(s_low, 3), round(s_high, 3)], 'usable': [round(a, 3), round(b, 3)],
                      'urdf_range_servo_cannot_reach': round((high - low) - (b - a), 3)}
    return rows


def mesh_files(source):
    folder = Path(source) / 'src' / 'ainex_simulations' / 'ainex_description' / 'meshes'
    same = [hashlib.sha256(p.read_bytes()).digest() == hashlib.sha256((MESHES / p.name).read_bytes()).digest()
            for p in sorted(folder.iterdir()) if p.suffix.lower() == '.stl']
    return {'files': len(same), 'identical': sum(same)}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--source', type=Path, help='checkout of github.com/Hiwonder/ainex')
    parser.add_argument('--also', type=Path, help='a second URDF of the AiNex, for example ainex_v2.urdf of AiNexGym')
    args = parser.parse_args()
    path = HERE / 'results.json'
    old = json.loads(path.read_text(encoding='utf-8')) if path.exists() else {}
    reference, model = import_urdf(HERE / 'ainex.urdf'), our_model()
    results = {'mujoco': mujoco.__version__, 'hiwonder_urdf': compare(reference, model),
               'imu_and_camera_at_zero': fixed_frames(reference, model)}
    if args.source:
        results['mesh_files'] = mesh_files(args.source)
    elif 'mesh_files' in old:
        results['mesh_files'] = old['mesh_files']
    if args.also:
        results['second_urdf'] = {'file': args.also.name, **compare(import_urdf(args.also), model, limits=False)}
    elif 'second_urdf' in old:
        results['second_urdf'] = old['second_urdf']
    results['left_right_symmetry_of_urdf'] = symmetry(reference)
    results['mirrored_poses'] = mirrored_poses(reference)
    results['joint_ranges_rad'] = usable_ranges(reference)
    path.write_text(json.dumps(results, indent=1) + '\n', encoding='utf-8', newline='\n')

    r = results['hiwonder_urdf']
    print(f"links {r['links']['compared']}, joints {r['joints']['compared']}, same parent {r['joints']['same_parent']}, "
          f"mass {r['links']['total_mass_reference_kg']:.4f} / {r['links']['total_mass_model_kg']:.4f} kg")
    for block in (r['links'], r['joints'], r['random_poses']):
        for key, value in block['largest_error'].items():
            print(f'  {key:22s} {value:.2e}')
    print('imu, camera:', results['imu_and_camera_at_zero'])


if __name__ == '__main__':
    main()
