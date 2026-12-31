# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Servo numbers of the AiNex and the conversion between model angles and servo positions.

Every angle here is an angle of the MuJoCo model, in radians. A bus servo counts 0 to 1000 over 240 degrees.

IDs, zero positions and directions: Hiwonder/ainex, ainex_kinematics/config/servo_controller.yaml (MIT).
For four joints Hiwonder's robot angle runs opposite to Hiwonder's own URDF, from which the model is built;
`sim_sign` is -1 for them. The evidence for each sign is in docs/SIM-TO-ROBOT.md.

checked: True where servo positions recorded on a physical AiNex, or Hiwonder's running code, fix the sign.
False where the sources do not settle it. A live robot needs tools/calibrate.py for both kinds.
"""
import math
from typing import NamedTuple

TICKS_PER_RADIAN = 1000 / math.radians(240)


class Servo(NamedTuple):
    id: int
    zero: int            # servo position at angle 0
    direction: int       # servo positions against Hiwonder's robot angle
    sim_sign: int = 1    # Hiwonder's robot angle against the model's angle
    checked: bool = True


SERVOS = {
    'l_ank_roll': Servo(1, 500, 1), 'r_ank_roll': Servo(2, 500, 1),
    'l_ank_pitch': Servo(3, 500, 1), 'r_ank_pitch': Servo(4, 500, 1),
    'l_knee': Servo(5, 240, 1), 'r_knee': Servo(6, 760, 1),
    'l_hip_pitch': Servo(7, 500, 1), 'r_hip_pitch': Servo(8, 500, 1),
    'l_hip_roll': Servo(9, 500, 1), 'r_hip_roll': Servo(10, 500, 1),
    'l_hip_yaw': Servo(11, 500, 1, checked=False), 'r_hip_yaw': Servo(12, 500, 1, checked=False),
    'l_sho_pitch': Servo(13, 875, -1), 'r_sho_pitch': Servo(14, 125, -1, -1),
    'l_sho_roll': Servo(15, 500, 1, -1), 'r_sho_roll': Servo(16, 500, 1, -1),
    'l_el_pitch': Servo(17, 500, 1, checked=False), 'r_el_pitch': Servo(18, 500, 1, checked=False),
    'l_el_yaw': Servo(19, 500, 1), 'r_el_yaw': Servo(20, 500, 1),
    'l_gripper': Servo(21, 500, 1, checked=False), 'r_gripper': Servo(22, 500, 1, checked=False),
    'head_pan': Servo(23, 500, 1, -1), 'head_tilt': Servo(24, 500, 1),
}
BY_ID = {s.id: n for n, s in SERVOS.items()}


def to_ticks(joint, angle, zero=None, sign=None):
    """Servo position (0 to 1000) for a model angle. Raises if the servo cannot reach it.

    `zero` and `sign` (servo positions against the model angle) replace the table, for a calibrated robot.
    """
    servo = SERVOS[joint]
    zero = servo.zero if zero is None else zero
    sign = servo.direction * servo.sim_sign if sign is None else sign
    ticks = zero + sign * round(angle * TICKS_PER_RADIAN)
    if not 0 <= ticks <= 1000:
        raise ValueError(f'{joint}: {angle:.3f} rad needs servo position {ticks}, outside 0 to 1000')
    return ticks


def to_radians(joint, ticks, zero=None, sign=None):
    """Model angle for a servo position."""
    servo = SERVOS[joint]
    zero = servo.zero if zero is None else zero
    sign = servo.direction * servo.sim_sign if sign is None else sign
    return sign * (ticks - zero) / TICKS_PER_RADIAN


def reach(joint, zero=None, sign=None):
    """Lowest and highest model angle the servo can reach."""
    return tuple(sorted((to_radians(joint, 0, zero, sign), to_radians(joint, 1000, zero, sign))))
