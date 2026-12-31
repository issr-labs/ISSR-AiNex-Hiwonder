# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""The simulated AiNex behind the interface every experiment uses.

    robot = SimRobot()                       # or SimRobot('path/to/scene.xml')
    robot.walk(0.15, 0, 0)                   # m/s, m/s, rad/s
    robot.set_joints({'head_pan': 0.3})      # radians; takes effect at the servo's pace
    robot.advance(2.0)                       # seconds of simulation
"""
import math

import mujoco
import numpy as np

from . import SCENE, tilt_degrees
from .arena import compiled
from .policy import KD, KP, LEGS, RATE, STANCE, TORQUE, WalkPolicy

SERVO_SPEED = math.radians(60) / 0.2  # rad/s, the speed Hiwonder's controller assumes
LEG_ARMATURE = 0.1  # kg m2, the value the walking policy was trained with; see experiment 003
ARMS_DOWN = {'l_sho_roll': -1.4, 'r_sho_roll': 1.4}


class SimRobot:
    def __init__(self, scene=SCENE, model=None):
        self.model = model or compiled(scene)
        m = self.model
        self.data = mujoco.MjData(m)
        self.joints = [m.actuator(a).name for a in range(m.nu)]
        self.act = {n: m.actuator(n).id for n in self.joints}
        self.qadr = {n: int(m.joint(n).qposadr[0]) for n in self.joints}
        self.vadr = {n: int(m.joint(n).dofadr[0]) for n in self.joints}
        self._leg_q = np.array([self.qadr[n] for n in LEGS])
        self._leg_v = np.array([self.vadr[n] for n in LEGS])
        self._leg_a = np.array([self.act[n] for n in LEGS])
        for a in self._leg_a:  # the gains and torque limit the policy was trained with
            m.actuator_gainprm[a, 0], m.actuator_biasprm[a, 1], m.actuator_biasprm[a, 2] = KP, -KP, -KD
            m.actuator_forcerange[a] = -TORQUE, TORQUE
        m.dof_armature[self._leg_v] = LEG_ARMATURE
        self.substeps = round(1 / RATE / m.opt.timestep)
        self.policy = WalkPolicy()
        self.on_step = None  # called after every control step, for recording
        self._renderers = {}
        self.reset()

    def reset(self, xy=(0.0, 0.0), yaw=0.0):
        d = self.data
        mujoco.mj_resetData(self.model, d)
        d.qpos[self._leg_q] = STANCE
        for name, angle in ARMS_DOWN.items():
            d.qpos[self.qadr[name]] = angle
        root = int(self.model.joint('root').qposadr[0])
        self._root = root
        d.qpos[root:root + 7] = [*xy, 0, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        mujoco.mj_forward(self.model, d)
        d.qpos[root + 2] = -min(d.site('r_sole').xpos[2], d.site('l_sole').xpos[2])
        mujoco.mj_forward(self.model, d)
        self.goal = {n: float(d.qpos[self.qadr[n]]) for n in self.joints}
        for n, a in self.act.items():
            d.ctrl[a] = self.goal[n]
        self.command = np.zeros(3)
        self.heading = None
        self.leg_control = 'policy'
        self.policy.reset()

    # commands
    def walk(self, vx=0.0, vy=0.0, yaw=0.0, heading=None):
        """Velocity in m/s and rad/s. With `heading` (rad, world) the turn rate is steered to hold it."""
        self.leg_control = 'policy'
        self.heading = heading
        self.command[:] = vx, vy, yaw

    def stop(self):
        self.walk(0, 0, 0)

    def set_joints(self, angles):
        """Goals in radians. Leg joints take the legs away from the walking policy until `walk` is called."""
        if any(n in LEGS for n in angles):
            self.leg_control = 'joints'
        self.goal.update({n: float(a) for n, a in angles.items()})

    # readings
    def joints_now(self):
        return {n: float(self.data.qpos[a]) for n, a in self.qadr.items()}

    def imu(self):
        """Angular velocity and the direction of gravity, both in the body frame."""
        r = self.data.body('body_link').xmat.reshape(3, 3)
        return self.data.qvel[3:6].copy(), -r[2].copy()

    @property
    def position(self):
        return self.data.body('body_link').xpos.copy()

    @property
    def yaw(self):
        r = self.data.body('body_link').xmat.reshape(3, 3)
        return math.atan2(r[1, 0], r[0, 0])

    @property
    def tilt(self):
        return tilt_degrees(self.data)

    @property
    def fallen(self):
        return self.tilt > 45 or self.position[2] < 0.13

    def camera(self, name='head_camera', width=640, height=480):
        """An RGB image from a camera in the scene."""
        key = (width, height)
        if key not in self._renderers:
            self._renderers[key] = mujoco.Renderer(self.model, height, width)
        self._renderers[key].update_scene(self.data, camera=name)
        return self._renderers[key].render()

    def close(self):
        for r in self._renderers.values():
            r.close()
        self._renderers = {}

    # time
    def step(self):
        """One control step, 0.01 s."""
        d, reach = self.data, SERVO_SPEED / RATE
        for n, a in self.act.items():
            if self.leg_control == 'policy' and n in LEGS:
                continue
            d.ctrl[a] += np.clip(self.goal[n] - d.ctrl[a], -reach, reach)
        if self.leg_control == 'policy':
            if self.heading is not None:
                error = (self.heading - self.yaw + math.pi) % (2 * math.pi) - math.pi
                self.command[2] = np.clip(1.5 * error, -0.5, 0.5)
            gyro, gravity = self.imu()
            target = self.policy.act(self.command, gyro, gravity, d.qpos[self._leg_q], d.qvel[self._leg_v])
            d.ctrl[self._leg_a] = target
            self.goal.update(zip(LEGS, map(float, target)))
        mujoco.mj_step(self.model, d, self.substeps)
        if self.on_step:
            self.on_step(self)

    def advance(self, seconds):
        for _ in range(round(seconds * RATE)):
            self.step()
