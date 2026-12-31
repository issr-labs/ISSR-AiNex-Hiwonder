# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Checks of the robot interface against the software stand-in of the board.

    python -m pytest -q tests/test_real.py
"""
import json
import math
import sys
import time
import types
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from issr_ainex import real, servos  # noqa: E402
from issr_ainex.policy import LEGS, STANCE  # noqa: E402
from issr_ainex.real import Decoder, FakeBoard, RealRobot, SafetyStop, packet  # noqa: E402
from issr_ainex.robot import SimRobot  # noqa: E402

WAVE = {'r_sho_pitch': 2.0, 'r_sho_roll': 0.0, 'r_el_yaw': 1.3, 'head_pan': 0.4, 'head_tilt': -0.3}


def fake(robot):
    return robot.board.port


def calibration(tmp_path, joints=servos.SERVOS, **changes):
    table = {n: {'zero': servos.SERVOS[n].zero, 'sign': servos.SERVOS[n].direction * servos.SERVOS[n].sim_sign}
             for n in joints}
    for n, c in changes.items():
        table[n].update(c)
    path = tmp_path / 'robot.json'
    path.write_text(json.dumps({'joints': table}))
    return path


def test_packet_bytes():
    # servo 1 to 500 in 1 s, the example at the end of Hiwonder's SDK, bytes built by that SDK
    assert packet(5, [1, 0xE8, 3, 1, 1, 0xF4, 1]).hex() == 'aa55050701e8030101f401f5'


def test_decoder_survives_noise_and_split_packets():
    good = packet(5, [3, 1, 7])
    broken = bytearray(good)
    broken[5] ^= 1
    stream = b'\x00\xaa' + good + bytes(broken) + good
    decoder, seen = Decoder(), []
    for i in range(len(stream)):
        seen += decoder.feed(stream[i:i + 1])
    assert len(seen) == 2 and decoder.damaged == 1


def test_ticks_round_trip():
    for n in servos.SERVOS:
        low, high = servos.reach(n)
        for a in np.linspace(low + 0.005, high - 0.005, 50):
            assert abs(servos.to_radians(n, servos.to_ticks(n, a)) - a) <= 0.5 / servos.TICKS_PER_RADIAN + 1e-9


def test_recorded_rest_pose_is_the_model_with_arms_down():
    rest = {13: 835, 14: 165, 15: 830, 16: 170}  # upper arms in the recorded 'stand' action
    pose = {servos.BY_ID[i]: servos.to_radians(servos.BY_ID[i], t) for i, t in rest.items()}
    assert pose['l_sho_roll'] == pytest.approx(-1.38, abs=.01) and pose['r_sho_roll'] == pytest.approx(1.38, abs=.01)
    assert pose['l_sho_pitch'] == pytest.approx(pose['r_sho_pitch'])


def test_same_commands_same_angles_as_simulation():
    sim, robot = SimRobot(), RealRobot(speed_limit=1.0)
    for r in (sim, robot):
        r.set_joints(WAVE)
        r.advance(4.0)
    there, here = robot.joints_now(), sim.joints_now()
    for n, a in WAVE.items():
        assert there[n] == pytest.approx(a, abs=0.003)
        assert there[n] == pytest.approx(here[n], abs=0.06), n


def test_uncommanded_joints_are_left_alone():
    robot = RealRobot()
    robot.set_joints({'head_pan': 0.2})
    robot.advance(1)
    assert {i for _, goals, _ in fake(robot).commands for i in goals} == {23}


def test_speed_and_reach_are_limited():
    robot = RealRobot(speed_limit=1.0)
    robot.set_joints({'r_sho_pitch': -2.0})
    assert 'r_sho_pitch' in robot.clamped
    robot.advance(3)
    assert robot.joints_now()['r_sho_pitch'] == pytest.approx(-0.52, abs=0.01)
    robot.set_joints({'head_pan': 1.5})
    robot.advance(0.5)
    assert robot.joints_now()['head_pan'] < 0.52
    ticks = [goals[23] for _, goals, _ in fake(robot).commands if 23 in goals]
    assert max(abs(a - b) for a, b in zip(ticks, ticks[1:])) <= 6  # 1 rad/s at 50 Hz is 4.8 positions


def test_recorded_robot_poses_are_inside_the_limits():
    recorded = [  # servo positions 1 to 24 without 21 to 24: rest, walking stance, two kick poses
        [500, 500, 640, 360, 500, 500, 350, 650, 500, 500, 500, 500, 835, 165, 830, 170, 500, 500, 150, 850],
        [500, 500, 640, 360, 507, 493, 290, 710, 500, 500, 500, 499, 875, 125, 835, 165, 500, 500, 40, 960],
        [440, 460, 733, 360, 535, 540, 369, 650, 490, 520, 500, 500, 885, 115, 830, 170, 500, 500, 70, 930],
        [540, 550, 640, 444, 460, 545, 350, 761, 480, 510, 500, 500, 885, 115, 830, 170, 500, 500, 70, 930]]
    robot = RealRobot()
    for ticks in recorded:
        for i, t in enumerate(ticks, 1):
            n = servos.BY_ID[i]
            low, high = robot.limits[n]
            assert low <= servos.to_radians(n, t) <= high, n
    for bent in ('l_knee', 'r_knee'):  # no knee bends backwards
        assert min(abs(a) for a in robot.limits[bent]) <= 0.05


def test_sending_needs_calibration(tmp_path):
    with pytest.raises(ValueError):
        RealRobot(send=True)
    port = FakeBoard()
    robot = RealRobot(send=True, port=port, calibration=calibration(tmp_path, ['head_pan']), realtime=False)
    robot.set_joints({'head_pan': 0.1})
    with pytest.raises(PermissionError):
        robot.set_joints({'r_gripper': 0.1})
    robot.advance(0.2)
    assert {i for _, goals, _ in port.commands for i in goals} == {23}


def test_calibrated_sign_and_zero_are_used(tmp_path):
    path = calibration(tmp_path, head_tilt={'zero': 510, 'sign': -1})
    robot = RealRobot(calibration=path)
    robot.set_joints({'head_tilt': 0.5})
    robot.advance(3)
    assert fake(robot).commands[-1][1][24] == 510 - round(0.5 * servos.TICKS_PER_RADIAN)


@pytest.mark.parametrize('fault', ['hot', 'battery', 'silent'])
def test_faults_stop_the_robot(fault):
    robot = RealRobot()
    if fault == 'hot':
        fake(robot).temperature[7] = 80
    elif fault == 'battery':
        fake(robot).battery = 9.5
    else:
        read = fake(robot)._servo
        fake(robot)._servo = lambda d: None if d[0] == real.READ_TEMPERATURE else read(d)
    robot.set_joints({'head_pan': 2.0})
    with pytest.raises(SafetyStop):
        robot.advance(13)
    with pytest.raises(SafetyStop):
        robot.step()
    assert not fake(robot).motion


def test_watchdog_stops_moving_servos():
    robot = RealRobot(realtime=True, port=FakeBoard())
    robot.set_joints({'head_pan': 1.0})
    for _ in range(10):
        robot.step()
    time.sleep(0.6)
    assert robot.stopped and 'no control step' in robot.stopped
    robot.resume()
    robot.set_joints({'head_pan': 0.05})
    robot.advance(0.3)
    time.sleep(0.5)  # idle after a finished move is not a fault
    assert robot.stopped is None
    robot.close()


def test_torque_off_and_on():
    robot = RealRobot()
    robot.torque_off()
    assert not any(fake(robot).torque.values())
    with pytest.raises(SafetyStop):
        robot.step()
    robot.torque_on()
    robot.advance(0.1)


def test_imu_gives_the_direction_of_gravity():
    robot = RealRobot()
    _, gravity = robot.imu()
    assert gravity == pytest.approx([0, 0, -1], abs=1e-6)
    turn = robot._imu_axes.T @ np.array([math.sin(0.3), 0, math.cos(0.3)])
    robot.advance(1)
    fake(robot).acceleration = tuple(turn)
    robot.advance(6)
    assert robot.tilt == pytest.approx(math.degrees(0.3), abs=0.5)


def test_policy_walking_starts_only_from_the_stance():
    robot = RealRobot(walker='policy')
    with pytest.raises(RuntimeError):
        robot.walk(0.1)
    robot.set_joints(dict(zip(LEGS, STANCE)))
    robot.advance(2)
    robot.walk(0.1)
    robot.advance(1)
    times = [t for t, goals, _ in fake(robot).commands if 5 in goals][-20:]
    gaps = np.diff(times) / 0.02  # at most 50 Hz; no packet when no servo position changed
    assert gaps.min() > 0.9 and gaps == pytest.approx(np.round(gaps), abs=1e-6)


class PhysicsBoard(FakeBoard):
    """The stand-in with the MuJoCo robot behind it: servo commands move the model, readings come from it."""

    def __init__(self):
        self.sim = SimRobot()
        super().__init__(clock=lambda: self.sim.data.time)
        self.sim.model.actuator_forcerange[self.sim._leg_a] = -3.43, 3.43

    def _update(self):
        angles = self.sim.joints_now()
        self.position = {s.id: servos.to_ticks(n, angles[n]) for n, s in servos.SERVOS.items()}

    def _servo(self, d):
        super()._servo(d)
        self.motion.clear()
        if d[0] == real.MOVE:
            for i, ticks in self.commands[-1][1].items():
                n = servos.BY_ID[i]
                self.sim.data.ctrl[self.sim.act[n]] = servos.to_radians(n, ticks)

    def tick(self, robot):
        import mujoco
        mujoco.mj_step(self.sim.model, self.sim.data, self.sim.substeps)
        self.acceleration = tuple(self.sim.data.sensor('accelerometer').data / 9.81)
        self.gyro = tuple(np.degrees(self.sim.data.sensor('gyro').data))


@pytest.mark.parametrize('command', [(0.15, 0, 0), (0.15, 0, 0.4), (-0.1, 0, 0)])
def test_walks_the_simulated_robot_through_packets(command):
    port = PhysicsBoard()
    robot = RealRobot(port=port, walker='policy')
    robot.on_step = port.tick
    robot.advance(1)  # stand still, find gravity
    start, worst = port.sim.position, 0.0
    robot.walk(*command)
    for _ in range(1000):
        robot.step()
        worst = max(worst, abs(robot.tilt - port.sim.tilt))
    moved = port.sim.position - start
    print(f'{command}: moved {moved[0]:.2f} m, {moved[1]:.2f} m in 10 s, tilt error of the IMU filter up to {worst:.1f} deg')
    assert not port.sim.fallen
    if command[2] == 0:
        assert moved[0] / (10 * command[0]) > 0.5
    assert worst < 8


def test_hiwonder_walking_is_scaled_to_its_strides(monkeypatch):
    calls = []

    class GaitManager:
        def move(self, *a, **k):
            calls.append(a)

        def stop(self):
            calls.append('stop')
    module = types.ModuleType('ainex_kinematics.gait_manager')
    module.GaitManager = GaitManager
    monkeypatch.setitem(sys.modules, 'ainex_kinematics', types.ModuleType('ainex_kinematics'))
    monkeypatch.setitem(sys.modules, 'ainex_kinematics.gait_manager', module)
    robot = RealRobot(walker=real.HiwonderWalker(top_speed=0.1))
    robot.walk(0.05, 0, -5)
    robot.stop()
    assert calls == [(2, 0.01, 0.0, -10.0), 'stop']
    with pytest.raises(RuntimeError):
        RealRobot().walk(0.1)
