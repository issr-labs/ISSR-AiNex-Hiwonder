# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Jumps and flips as a few leg poses in a row, many at a time (mujoco.rollout). Used by experiments 013 and 014.

A move is 17 numbers: hip, knee and ankle of four poses (crouch, push, air, landing), the time to crouch, the time of
the push, the time in the air pose, the arm swing, and the seconds before the slow return to standing. Both legs alike.

The leg servo is a motor with a voltage limit: `torque` at rest, falling in a straight line to none at `speed`.
"""
import math
import sys
from pathlib import Path

import mujoco
import numpy as np
from mujoco import rollout

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from issr_ainex import SCENE  # noqa: E402
from issr_ainex.policy import LEGS, STANCE  # noqa: E402
from issr_ainex.robot import SimRobot  # noqa: E402

TORQUE, SPEED = 3.43, math.radians(60) / 0.2  # Nm and rad/s, HX-35H at 11.1 V
ARMATURE = 0.01  # kg m2 at the joint; not known for this servo, see the results
KP = 100.0  # Nm/rad: the servo gives all it has when it is 2 degrees or more off
SETTLE = 0.3  # s of standing before the crouch
STANCE = dict(zip(LEGS, STANCE))
#            crouch            push             air              landing          t crouch push air  arms return
LOW = np.array([-2.0, 0.2, -1.2, -1.2, -.3, -1.2, -2.0, 0.0, -1.2, -1.8, 0.2, -1.2, .12, .05, .02, -2.0, .2])
HIGH = np.array([0.6, 2.05, 1.6, 1.0, 1.4, 1.2, 0.8, 2.05, 1.6, 0.4, 2.0, 1.6, .60, .40, .60, 2.0, .8])
START = np.array([-.9, 1.6, .7, -.1, .3, .4, -.6, 1.1, .5, -.7, 1.3, .6, .35, .2, .1, 0, .3])


class Leaper:
    def __init__(self, torque=TORQUE, speed=SPEED, armature=ARMATURE, scene=SCENE, threads=3, upright=True):
        self.upright = upright
        spec = mujoco.MjSpec.from_file(str(scene))
        for side in 'lr':
            foot = spec.geom(f'{side}_foot')
            for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
                at = [foot.pos[0] + sx * foot.size[0], foot.pos[1] + sy * foot.size[1], foot.pos[2] - foot.size[2]]
                foot.parent.add_site(name=f'{side}_corner{i}', pos=at, size=[.001, 0, 0], rgba=[0, 0, 0, 0])
                spec.add_sensor(type=mujoco.mjtSensor.mjSENS_FRAMEPOS, objtype=mujoco.mjtObj.mjOBJ_SITE,
                                objname=f'{side}_corner{i}', name=f'{side}_corner{i}')
        spec.add_sensor(type=mujoco.mjtSensor.mjSENS_SUBTREECOM, objtype=mujoco.mjtObj.mjOBJ_BODY, objname='body_link', name='com')
        spec.add_sensor(type=mujoco.mjtSensor.mjSENS_SUBTREELINVEL, objtype=mujoco.mjtObj.mjOBJ_BODY, objname='body_link', name='comvel')
        spec.add_sensor(type=mujoco.mjtSensor.mjSENS_FRAMEPOS, objtype=mujoco.mjtObj.mjOBJ_BODY, objname='head_tilt_link', name='head')
        spec.add_sensor(type=mujoco.mjtSensor.mjSENS_FRAMEPOS, objtype=mujoco.mjtObj.mjOBJ_BODY, objname='body_link', name='trunk')
        spec.add_sensor(type=mujoco.mjtSensor.mjSENS_FRAMEZAXIS, objtype=mujoco.mjtObj.mjOBJ_XBODY, objname='body_link', name='up')
        spec.add_sensor(type=mujoco.mjtSensor.mjSENS_GYRO, objtype=mujoco.mjtObj.mjOBJ_SITE, objname='imu', name='spin') if spec.site('imu') else None
        self.model = m = spec.compile()
        self.robot = r = SimRobot(model=m)
        a, v = r._leg_a, r._leg_v
        m.actuator_gainprm[a, 0], m.actuator_biasprm[a, 1], m.actuator_biasprm[a, 2] = KP, -KP, -.3
        m.actuator_forcerange[a] = -torque, torque
        m.dof_damping[v] = torque / speed if speed else 0.0  # the motor's own back voltage
        m.dof_armature[v] = armature
        self.legs, self.arms = a, [r.act['l_sho_pitch'], r.act['r_sho_pitch']]
        r.reset()
        self.qpos, self.qvel = r.data.qpos.copy(), r.data.qvel.copy()
        self.rest = r.data.ctrl.copy()
        self.threads = threads
        self.dt = m.opt.timestep
        self.nq, self.nv = m.nq, m.nv
        self.adr = {m.sensor(i).name: slice(m.sensor_adr[i], m.sensor_adr[i] + m.sensor_dim[i]) for i in range(m.nsensor)}

    def controls(self, moves, seconds):
        """Servo goals of every move at every time step: (moves, steps, servos)."""
        n, dt = len(moves), self.dt
        t = np.arange(round(seconds / dt)) * dt
        ctrl = np.tile(self.rest, (n, len(t), 1))
        rest = self.rest[self.legs]
        ease = lambda u: u * u * (3 - 2 * u)
        for k, p in enumerate(moves):
            pose = np.tile(rest, (4, 1))
            for i in range(4):
                hip, knee, ankle = p[3 * i:3 * i + 3]
                for side, sign in (('l', 1), ('r', -1)):
                    for joint, value in (('hip_pitch', hip), ('knee', knee), ('ank_pitch', ankle)):
                        pose[i, LEGS.index(f'{side}_{joint}')] = sign * value
            t1 = SETTLE + p[12]
            t2 = t1 + p[13]
            t3 = t2 + p[14]
            t4 = t3 + p[16]
            u = ease(np.clip((t - SETTLE) / p[12], 0, 1))[:, None]
            back = ease(np.clip((t - t4) / .8, 0, 1))[:, None]
            goal = np.where((t < t1)[:, None], rest + (pose[0] - rest) * u, pose[1])
            goal = np.where((t >= t2)[:, None], pose[2], goal)
            goal = np.where((t >= t3)[:, None], pose[3] + (rest - pose[3]) * back, goal)
            ctrl[k][:, self.legs] = goal
            # the arms are the servos of the other experiments: 60 degrees in 0.2 s
            arm, now = np.zeros(len(t)), 0.0
            for begin, end, aim in ((SETTLE, t1, -p[15]), (t1, t3 + .1, p[15]), (t3 + .1, 99.0, 0.0)):
                part, way = (t >= begin) & (t < end), aim - now
                arm[part] = now + np.sign(way) * np.minimum(abs(way), SPEED * (t[part] - begin))
                now += np.sign(way) * min(abs(way), SPEED * (end - begin))
            ctrl[k][:, self.arms[0]] += arm
            ctrl[k][:, self.arms[1]] -= arm
        return ctrl

    def play(self, moves, seconds=2.6, rng=None, states=False):
        """What each move does, as a dict of arrays. With rng every row is a trial with small random differences."""
        n = len(moves)
        ctrl = self.controls(moves, seconds)
        q, v = np.tile(self.qpos, (n, 1)), np.tile(self.qvel, (n, 1))
        models = [self.model]
        if rng is not None:
            models = []
            for i in range(n):
                m = mujoco.MjModel.__copy__(self.model)
                m.body_mass[:] *= rng.uniform(.97, 1.03)
                grip = rng.uniform(.7, 1.0)
                for g in ('floor', 'l_foot', 'r_foot'):  # the higher of the two counts, so both change
                    m.geom(g).friction[0] = grip
                strength = rng.uniform(.95, 1.05)
                m.actuator_forcerange[self.legs] *= strength
                models.append(m)
            q[:, self.robot._leg_q] += rng.normal(0, .01, (n, 12))
            v[:, self.robot._leg_v] += rng.normal(0, .05, (n, 12))
        first = np.concatenate([np.zeros((n, 1)), q, v], 1)
        datas = [mujoco.MjData(self.model) for _ in range(self.threads)]
        state, sensor = rollout.rollout(models if len(models) > 1 else self.model, datas, first, ctrl)
        out = self.judge(state, sensor)
        out['ctrl'] = ctrl
        if states:
            out['state'], out['sensor'] = state, sensor
        return out

    def judge(self, state, sensor):
        a, dt = self.adr, self.dt
        corners = np.stack([sensor[..., a[f'{s}_corner{i}']][..., 2] for s in 'lr' for i in range(4)], -1)
        low = corners.min(-1)  # lowest point of either foot
        com, head, trunk = sensor[..., a['com']][..., 2], sensor[..., a['head']][..., 2], sensor[..., a['trunk']][..., 2]
        up = sensor[..., a['up']][..., 2]
        t = np.arange(low.shape[1]) * dt
        spin = state[..., 1 + self.nq + 4]  # rad/s about the body's side axis, forward positive
        down = (trunk < .10) | (head < .12)
        # a flight: both feet clear of the floor, before anything else has touched it. A jump counts only while the body is
        # within 45 degrees of upright (falling over with the legs in the air is not a jump); a flip may turn.
        clear = (low > .0005) & (np.cumsum(down, 1) == 0) & (t > SETTLE + .1)
        if self.upright:
            clear &= np.cumsum(up < math.cos(math.radians(45)), 1) == 0
        n = len(low)
        height, rise, air, back, speed, takeoff, landing = (np.zeros(n) for _ in range(7))
        for k in range(n):
            edges = np.flatnonzero(np.diff(np.r_[0, clear[k].astype(int), 0]))
            if len(edges):
                runs = edges.reshape(-1, 2)
                i, j = runs[np.argmax(runs[:, 1] - runs[:, 0])]
                height[k], air[k] = low[k, i:j].max(), (j - i) * dt
                rise[k] = com[k, i:j].max() - com[k, i]
                speed[k], takeoff[k], landing[k] = sensor[k, i, a['comvel']][2], t[i], t[min(j, len(t) - 1)]
            back[k] = -spin[k].sum() * dt
        still = np.abs(state[:, -100:, 1 + self.nq:1 + self.nq + 6]).max((1, 2)) < .4
        stands = (up[:, -100:].min(1) > math.cos(math.radians(20))) & (trunk[:, -1] > .17) & ~down.any(1) & still
        return dict(height=height, rise=rise, air=air, back=back, speed=speed, takeoff=takeoff, landing=landing, stands=stands,
                    up=up[:, -1], up_min=up.min(1), trunk=trunk[:, -1], bad=~np.isfinite(low).all(1))


def search(leaper, score, seconds, rng, seconds_each=2.6, start=START, spread=None, group=48, best=None):
    """Cross-entropy search for the move with the highest score. Returns the move, its score, and the number tried."""
    import time
    mean, wide = start.copy(), (HIGH - LOW) / 4 if spread is None else spread.copy()
    top, tried, until, stale = -np.inf, 0, time.time() + seconds, 0
    while time.time() < until:
        moves = np.clip(rng.normal(mean, wide, (group, len(LOW))), LOW, HIGH)
        if best is not None:
            moves[0] = best
        s = np.where((r := leaper.play(moves, seconds_each))['bad'], -1e9, score(r))
        tried += group
        order = np.argsort(s)[::-1]
        elite = moves[order[:group // 6]]
        mean, wide = .25 * mean + .75 * elite.mean(0), .25 * wide + .75 * elite.std(0) + .006 * (HIGH - LOW)
        stale += 1
        if s[order[0]] > top + 1e-3:
            best, top, stale = moves[order[0]].copy(), s[order[0]], 0
        if stale > 12:  # stuck: look around the best move again
            mean, wide, stale = best.copy(), (HIGH - LOW) / 10, 0
    return best, float(top), tried
