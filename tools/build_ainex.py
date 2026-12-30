# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Build the ISSR MuJoCo model of the Hiwonder AiNex from Hiwonder's robot description.

    python tools/build_ainex.py /path/to/Hiwonder-ainex

The input is a checkout of https://github.com/Hiwonder/ainex. The script reads the
xacro file (no ROS needed), copies the meshes and writes model/ainex.xml.
"""
import argparse
import ast
import math
import operator
import re
import shutil
import struct
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'model'
XACRO_NS = '{http://ros.org/wiki/xacro}'

# Servo stall torques from Hiwonder's product page: HX-35H / HX-35HM 35 kg.cm, HX-12H 12 kg.cm.
# Which joint carries which servo is not published. ISSR assumes 35 kg.cm in the legs.
LEG_TORQUE = 35 * 0.0980665
ARM_TORQUE = 12 * 0.0980665
KP_LEG, KP_ARM = 30.0, 8.0

# Vertical field of view from the 640x480, 1.085595 rad horizontal camera in Hiwonder's Gazebo file.
CAMERA_FOVY = math.degrees(2 * math.atan(math.tan(1.085595 / 2) * 480 / 640))

CROUCH = 0.25  # radians of hip bend in the standing pose
ARM_DOWN = 1.40  # radians of shoulder roll that brings the arms to the sides

OPS = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul,
       ast.Div: operator.truediv, ast.USub: operator.neg}


def evaluate(expr, props):
    """Evaluate the small arithmetic used inside ${...}."""
    def walk(node):
        if isinstance(node, ast.Constant) and isinstance(node.value, (int, float)):
            return node.value
        if isinstance(node, ast.Name):
            return float(props[node.id])
        if isinstance(node, ast.BinOp):
            return OPS[type(node.op)](walk(node.left), walk(node.right))
        if isinstance(node, ast.UnaryOp):
            return OPS[type(node.op)](walk(node.operand))
        raise ValueError(f'unsupported expression: {expr}')
    return walk(ast.parse(expr, mode='eval').body)


def expand(text, props):
    return re.sub(r'\$\{([^}]+)\}', lambda m: repr(evaluate(m.group(1), props)), text)


def floats(text):
    return [float(v) for v in text.split()]


def fmt(values):
    return ' '.join(f'{v:.9g}' for v in values)


def rpy_quat(r, p, y):
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]


def stl_bounds(path):
    data = path.read_bytes()
    count = struct.unpack_from('<I', data, 80)[0]
    if len(data) != 84 + 50 * count:
        raise ValueError(f'{path.name} is not a binary STL')
    low, high = [math.inf] * 3, [-math.inf] * 3
    for i in range(count):
        tri = struct.unpack_from('<9f', data, 84 + 50 * i + 12)
        for k, v in enumerate(tri):
            low[k % 3] = min(low[k % 3], v)
            high[k % 3] = max(high[k % 3], v)
    return low, high


def read_robot(description):
    path = description / 'urdf' / 'ainex.urdf.xacro'
    tree = ET.parse(path).getroot()
    props = {p.get('name'): float(p.get('value')) for p in tree.findall(XACRO_NS + 'property')}
    for element in tree.iter():
        for key, value in element.attrib.items():
            if '${' in value:
                element.set(key, expand(value, props))
    links = {link.get('name'): link for link in tree.findall('link')}
    joints = tree.findall('joint')
    return links, joints


def standing_pose(names):
    """Joint angles for a slight crouch with flat feet and the arms at the sides."""
    a = CROUCH
    pose = {
        'r_hip_pitch': a, 'r_knee': -2 * a, 'r_ank_pitch': -a,
        'l_hip_pitch': -a, 'l_knee': 2 * a, 'l_ank_pitch': a,
        'r_sho_roll': ARM_DOWN, 'l_sho_roll': -ARM_DOWN,
    }
    return [pose.get(n, 0.0) for n in names]


def build(source):
    description = source / 'src' / 'ainex_simulations' / 'ainex_description'
    links, joints = read_robot(description)
    children = {}
    for joint in joints:
        children.setdefault(joint.find('parent').get('link'), []).append(joint)

    meshes_out = OUT / 'meshes'
    meshes_out.mkdir(parents=True, exist_ok=True)

    model = ET.Element('mujoco', model='issr_ainex')
    ET.SubElement(model, 'compiler', angle='radian', meshdir='meshes', autolimits='true')
    ET.SubElement(model, 'option', timestep='0.002', integrator='implicitfast', cone='elliptic')

    default = ET.SubElement(model, 'default')
    robot_default = ET.SubElement(default, 'default', attrib={'class': 'ainex'})
    ET.SubElement(robot_default, 'joint', damping='0.05', armature='0.004', frictionloss='0.02')
    visual = ET.SubElement(robot_default, 'default', attrib={'class': 'visual'})
    ET.SubElement(visual, 'geom', type='mesh', contype='0', conaffinity='0', group='2', material='dark')
    collision = ET.SubElement(robot_default, 'default', attrib={'class': 'collision'})
    ET.SubElement(collision, 'geom', contype='0', conaffinity='1', group='3', friction='1 0.005 0.0001')

    asset = ET.SubElement(model, 'asset')
    ET.SubElement(asset, 'material', name='dark', rgba='0.16 0.17 0.19 1')

    world = ET.SubElement(model, 'worldbody')
    joint_order = []

    def add_link(parent_element, name, joint):
        link = links[name]
        attrib = {'name': name}
        if joint is not None:
            origin = joint.find('origin')
            attrib['pos'] = fmt(floats(origin.get('xyz', '0 0 0')))
            rpy = floats(origin.get('rpy', '0 0 0'))
            if any(rpy):
                attrib['quat'] = fmt(rpy_quat(*rpy))
        else:
            attrib['childclass'] = 'ainex'
        body = ET.SubElement(parent_element, 'body', attrib=attrib)
        if joint is None:
            ET.SubElement(body, 'freejoint', name='root')
        elif joint.get('type') == 'revolute':
            limit = joint.find('limit')
            ET.SubElement(body, 'joint', name=joint.get('name'), type='hinge',
                          axis=fmt(floats(joint.find('axis').get('xyz'))),
                          range=fmt([float(limit.get('lower')), float(limit.get('upper'))]))
            joint_order.append(joint.get('name'))

        inertial = link.find('inertial')
        if inertial is not None:
            origin = inertial.find('origin')
            if any(floats(origin.get('rpy', '0 0 0'))):
                raise ValueError(f'{name}: rotated inertial frame is not handled')
            i = inertial.find('inertia')
            ET.SubElement(body, 'inertial', pos=fmt(floats(origin.get('xyz'))),
                          mass=inertial.find('mass').get('value'),
                          fullinertia=fmt([float(i.get(k)) for k in ('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz')]))

        mesh = link.find('visual/geometry/mesh')
        if mesh is not None:
            file = mesh.get('filename').rsplit('/', 1)[1]
            shutil.copyfile(description / 'meshes' / file, meshes_out / file)
            ET.SubElement(asset, 'mesh', name=name, file=file)
            ET.SubElement(body, 'geom', attrib={'class': 'visual', 'mesh': name})
            if name.endswith('_ank_roll_link'):
                low, high = stl_bounds(meshes_out / file)
                sole = 0.006
                side = name[0]
                ET.SubElement(body, 'geom', attrib={
                    'class': 'collision', 'name': f'{side}_foot', 'type': 'box',
                    'size': fmt([(high[0] - low[0]) / 2, (high[1] - low[1]) / 2, sole / 2]),
                    'pos': fmt([(high[0] + low[0]) / 2, (high[1] + low[1]) / 2, low[2] + sole / 2])})
                ET.SubElement(body, 'site', name=f'{side}_sole',
                              pos=fmt([(high[0] + low[0]) / 2, (high[1] + low[1]) / 2, low[2]]), size='0.004')
            else:
                ET.SubElement(body, 'geom', attrib={'class': 'collision', 'type': 'mesh', 'mesh': name})

        for child_joint in children.get(name, []):
            child = child_joint.find('child').get('link')
            if child == 'imu_link':
                origin = child_joint.find('origin')
                ET.SubElement(body, 'site', name='imu', pos=fmt(floats(origin.get('xyz'))),
                              quat=fmt(rpy_quat(*floats(origin.get('rpy', '0 0 0')))), size='0.005')
            elif child == 'camera_link':
                origin = child_joint.find('origin')
                # MuJoCo cameras look along -z: image right is -y of the robot, image up is +z.
                ET.SubElement(body, 'camera', name='head_camera', pos=fmt(floats(origin.get('xyz'))),
                              xyaxes='0 -1 0 0 0 1', fovy=f'{CAMERA_FOVY:.4f}')
            else:
                add_link(body, child, child_joint)

    add_link(world, 'body_link', None)

    # Hiwonder's description mounts the camera on the body. The real camera tilts with the head.
    bodies = {b.get('name'): b for b in world.iter('body')}
    base, camera = bodies['body_link'], bodies['body_link'].find('camera')
    offset = [0.0, 0.0, 0.0]
    for name in ('head_pan_link', 'head_tilt_link'):
        offset = [o + v for o, v in zip(offset, floats(bodies[name].get('pos')))]
    base.remove(camera)
    camera.set('pos', fmt([p - o for p, o in zip(floats(camera.get('pos')), offset)]))
    bodies['head_tilt_link'].append(camera)

    actuator = ET.SubElement(model, 'actuator')
    for name in joint_order:
        leg = any(part in name for part in ('hip', 'knee', 'ank'))
        torque = LEG_TORQUE if leg else ARM_TORQUE
        ET.SubElement(actuator, 'position', name=name, joint=name, kp=f'{KP_LEG if leg else KP_ARM:g}',
                      dampratio='1', forcerange=fmt([-torque, torque]), inheritrange='1')

    sensor = ET.SubElement(model, 'sensor')
    ET.SubElement(sensor, 'gyro', name='gyro', site='imu')
    ET.SubElement(sensor, 'accelerometer', name='accelerometer', site='imu')
    ET.SubElement(sensor, 'framequat', name='orientation', objtype='site', objname='imu')
    for name in joint_order:
        ET.SubElement(sensor, 'jointpos', name=f'{name}_pos', joint=name)

    # Standing keyframe: put the soles on the floor.
    import mujoco
    ET.indent(model)
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / 'ainex.xml'
    path.write_text(ET.tostring(model, encoding='unicode') + '\n', encoding='utf-8')
    compiled = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(compiled)
    angles = standing_pose(joint_order)
    data.qpos[:7] = [0, 0, 0, 1, 0, 0, 0]
    data.qpos[7:] = angles
    mujoco.mj_forward(compiled, data)
    height = -min(data.site('r_sole').xpos[2], data.site('l_sole').xpos[2])
    keyframe = ET.SubElement(model, 'keyframe')
    ET.SubElement(keyframe, 'key', name='stand', qpos=fmt([0, 0, height, 1, 0, 0, 0] + angles),
                  ctrl=fmt(angles))
    ET.indent(model)
    header = ('<!-- ISSR AiNex MuJoCo model. Built by tools/build_ainex.py. Do not edit by hand.\n'
              '     Model: Copyright 2026 Indian School of Space and Robotics (ISSR), CC BY 4.0.\n'
              '     Meshes and kinematics: Copyright Hiwonder, see LICENSE-HIWONDER and NOTICE. -->\n')
    path.write_text(header + ET.tostring(model, encoding='unicode') + '\n', encoding='utf-8')

    shutil.copyfile(source / 'LICENSE', OUT / 'LICENSE-HIWONDER')
    commit = subprocess.run(['git', '-C', str(source), 'rev-parse', 'HEAD'],
                            capture_output=True, text=True, check=True).stdout.strip()
    (OUT / 'SOURCE').write_text(f'https://github.com/Hiwonder/ainex\ncommit {commit}\n', encoding='utf-8')
    total = sum(float(b.find('inertial').get('mass')) for b in world.iter('body') if b.find('inertial') is not None)
    print(f'wrote {path.relative_to(ROOT)}: {len(joint_order)} joints, {total:.3f} kg, stand height {height:.3f} m')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path, help='checkout of github.com/Hiwonder/ainex')
    build(parser.parse_args().source.resolve())
