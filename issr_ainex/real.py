# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""The physical AiNex behind the same calls as SimRobot.

    robot = RealRobot()                                     # dry run: a software stand-in of the board
    robot = RealRobot(send=True, calibration='robot.json')  # moves a robot, after tools/calibrate.py
    robot.set_joints({'head_pan': 0.3})
    robot.advance(1.0)

Angles are angles of the MuJoCo model; servos.py converts them. Tested against FakeBoard, the software
stand-in. Follow docs/SIM-TO-ROBOT.md on the first day with a robot.

The packet format follows Hiwonder's ros_robot_controller_sdk.py (github.com/Hiwonder/ainex, MIT).
"""
import json
import math
import struct
import threading
import time
from pathlib import Path

import mujoco
import numpy as np

from . import ROOT
from .policy import LEGS, LIMITS, RATE, STANCE, WalkPolicy
from .servos import SERVOS, TICKS_PER_RADIAN, reach, to_radians, to_ticks

BUS_SERVO, IMU, SYSTEM = 5, 7, 0
MOVE, STOP, READ_POSITION, READ_VOLTAGE, READ_TEMPERATURE, TORQUE_ON, TORQUE_OFF = 1, 3, 5, 7, 9, 0x0B, 0x0C
SERVO_SPEED = math.radians(60) / 0.2 * TICKS_PER_RADIAN  # servo positions per second

SEND_EVERY = 2          # control steps between servo commands: 50 Hz, Hiwonder's servo_control_cycle
SPEED_LIMIT = 1.5       # rad/s for set_joints; the servo's own limit is about 5.2
REST_SAMPLES = 50       # IMU reports averaged at the start to find the direction of gravity
WATCHDOG = 0.3          # s without step() before the servos are told to stop where they are
MAX_TEMPERATURE = 65    # degrees C
MIN_BATTERY = 9.9       # V, 3.3 V for each of the three cells

# Model angles a robot may be sent, inside the +-2.09 rad of the URDF. Legs: the human-like ranges of AiNexGym's
# build_v2_urdf.py (Apache-2.0). Head: the ranges in Hiwonder's tracking examples. Shoulder roll: just past the
# recorded rest pose, so that the arm does not press on the body.
SAFE = {'l_hip_yaw': (-.6, .6), 'l_hip_roll': (-.5, .5), 'l_hip_pitch': (-1.6, .6), 'l_knee': (-.05, 2.0),
        'l_ank_pitch': (-.8, 1.2), 'l_ank_roll': (-.5, .5), 'r_hip_yaw': (-.6, .6), 'r_hip_roll': (-.5, .5),
        'r_hip_pitch': (-.6, 1.6), 'r_knee': (-2.0, .05), 'r_ank_pitch': (-1.2, .8), 'r_ank_roll': (-.5, .5),
        'l_sho_roll': (-1.45, 2.09), 'r_sho_roll': (-2.09, 1.45), 'head_pan': (-1.57, 1.57), 'head_tilt': (-1.05, .52)}


class SafetyStop(RuntimeError):
    """The robot was stopped and holds its position."""


def crc8(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8C if crc & 1 else 0)
    return crc


def packet(function, data):
    body = bytes([function, len(data)]) + bytes(data)
    return b'\xaa\x55' + body + bytes([crc8(body)])


class Decoder:
    """Turns a byte stream into (function, data) packets and drops damaged ones."""

    def __init__(self):
        self.buffer, self.damaged = b'', 0

    def feed(self, data):
        self.buffer += data
        while True:
            start = self.buffer.find(b'\xaa\x55')
            if start < 0:
                self.buffer = self.buffer[-1:]
                return
            self.buffer = self.buffer[start:]
            if len(self.buffer) < 5 or len(self.buffer) < 5 + self.buffer[3]:
                return
            size = 5 + self.buffer[3]
            frame = self.buffer[:size]
            if crc8(frame[2:-1]) != frame[-1]:
                self.damaged += 1
                self.buffer = self.buffer[2:]
                continue
            self.buffer = self.buffer[size:]
            yield frame[2], frame[4:-1]


class FakeBoard:
    """Stand-in for the controller board: decodes packets, moves 24 servos, answers reads, streams the IMU.

    It has no physics. It shows that the right servos get the right numbers, not that the robot stays up.
    """

    def __init__(self, clock=time.monotonic):
        self.clock, self.decoder, self.out = clock, Decoder(), b''
        self.position = {s.id: float(s.zero) for s in SERVOS.values()}
        self.motion = {}  # id: (start time, start position, goal, duration)
        self.torque = dict.fromkeys(self.position, True)
        self.temperature = dict.fromkeys(self.position, 35)
        self.battery, self.acceleration, self.gyro = 11.8, (0.0, 1.0, 0.0), (0.0, 0.0, 0.0)
        self.reports = 0  # IMU and battery reports sent, 100 a second
        self.started = clock()
        self.commands = []  # (time, {id: position}, duration) of every move, for tests

    def _update(self):
        now = self.clock()
        for i, (t, start, goal, duration) in list(self.motion.items()):
            part = min(1.0, (now - t) / duration) if duration > 0 else 1.0
            self.position[i] = start + (goal - start) * part
            if part == 1.0:
                del self.motion[i]

    def write(self, data):
        for function, d in self.decoder.feed(bytes(data)):
            if function == BUS_SERVO:
                self._servo(d)

    def _servo(self, d):
        self._update()
        now, command = self.clock(), d[0]
        if command == MOVE:
            duration = struct.unpack_from('<H', d, 1)[0] / 1000
            goals = dict(struct.unpack_from('<BH', d, 4 + 3 * k) for k in range(d[3]))
            self.commands.append((now, goals, duration))
            for i, goal in goals.items():
                if self.torque[i]:
                    needed = abs(goal - self.position[i]) / SERVO_SPEED
                    self.motion[i] = (now, self.position[i], goal, max(duration, needed))
        elif command == STOP:
            for i in d[2:2 + d[1]]:
                self.motion.pop(i, None)
        elif command in (TORQUE_ON, TORQUE_OFF):
            self.torque[d[1]] = command == TORQUE_ON
            self.motion.pop(d[1], None)
        elif command in (READ_POSITION, READ_VOLTAGE, READ_TEMPERATURE):
            i = d[1]
            form, value = {READ_POSITION: ('<BBbh', round(self.position[i])),
                           READ_VOLTAGE: ('<BBbH', round(self.battery * 1000)),
                           READ_TEMPERATURE: ('<BBbB', self.temperature[i])}[command]
            self.out += packet(BUS_SERVO, struct.pack(form, i, command, 0, value))

    def read(self):
        self._update()
        due = math.floor((self.clock() - self.started) * 100 + 1e-6) + 1
        if due > self.reports:
            self.out += packet(IMU, struct.pack('<6f', *self.acceleration, *self.gyro)) * min(due - self.reports, 20)
            self.out += packet(SYSTEM, struct.pack('<BH', 4, round(self.battery * 1000)))
            self.reports = due
        out, self.out = self.out, b''
        return out

    def close(self):
        pass


class SerialPort:
    """The board's USB serial port. Hiwonder's ROS driver must not have it open at the same time."""

    def __init__(self, device='/dev/rrc', baud=1000000):
        import serial
        self.port = serial.Serial(None, baud, timeout=0)
        self.port.rts = self.port.dtr = False
        self.port.port = device
        self.port.open()

    def write(self, data):
        self.port.write(data)

    def read(self):
        return self.port.read(4096)

    def close(self):
        self.port.close()


class Board:
    """Commands and readings of the controller board over a port."""

    def __init__(self, port):
        self.port, self.decoder, self.lock = port, Decoder(), threading.RLock()
        self.replies, self.imu, self.imu_count, self.battery = {}, None, 0, None

    def _write(self, data):
        with self.lock:
            self.port.write(packet(BUS_SERVO, data))

    def poll(self):
        with self.lock:
            for function, d in self.decoder.feed(self.port.read()):
                if function == IMU and len(d) >= 24:
                    self.imu, self.imu_count = struct.unpack_from('<6f', d), self.imu_count + 1
                elif function == SYSTEM and d[0] == 4:
                    self.battery = struct.unpack_from('<H', d, 1)[0] / 1000
                elif function == BUS_SERVO and len(d) > 3 and d[2] == 0:
                    self.replies[d[0], d[1]] = d[3:]

    def move(self, ticks, seconds):
        """ticks: {servo id: position}"""
        data = struct.pack('<BHB', MOVE, round(seconds * 1000), len(ticks))
        self._write(data + b''.join(struct.pack('<BH', i, t) for i, t in ticks.items()))

    def stop(self, ids):
        self._write(bytes([STOP, len(ids), *ids]))

    def torque(self, i, on):
        self._write(bytes([TORQUE_ON if on else TORQUE_OFF, i]))

    def ask(self, command, i):
        """Request a reading without waiting; `poll` puts the answer in `replies`."""
        self._write(bytes([command, i]))

    def _read(self, command, i, form, tries=5):
        for _ in range(tries):
            self.replies.pop((i, command), None)
            self._write(bytes([command, i]))
            end = time.monotonic() + 0.05
            while time.monotonic() < end:
                self.poll()
                if (i, command) in self.replies:
                    return struct.unpack_from(form, self.replies[i, command])[0]
                time.sleep(0.001)
        return None

    def position(self, i):
        return self._read(READ_POSITION, i, '<h')

    def temperature(self, i):
        return self._read(READ_TEMPERATURE, i, '<B')

    def voltage(self, i):
        value = self._read(READ_VOLTAGE, i, '<H')
        return None if value is None else value / 1000


class HiwonderWalker:
    """Hiwonder's own walking service, through its GaitManager. Runs on the robot, where ROS is.

    top_speed: forward speed in m/s measured on this robot at the largest stride, 0.02 m, in gear 2.
    """
    STRIDE, SIDE, TURN, GEAR = 0.02, 0.02, 10.0, 2  # Hiwonder's recommended limits: m, m, degrees

    def __init__(self, top_speed):
        from ainex_kinematics.gait_manager import GaitManager
        self.gait, self.top_speed = GaitManager(), top_speed

    def walk(self, vx, vy, yaw):
        if vx == vy == yaw == 0:
            return self.gait.stop()
        part = lambda v, top: max(-1.0, min(1.0, v / top))  # noqa: E731
        # the sign of the turn has to be confirmed on the robot
        self.gait.move(self.GEAR, part(vx, self.top_speed) * self.STRIDE, part(vy, LIMITS['vy'][1]) * self.SIDE,
                       part(yaw, LIMITS['yaw'][1]) * self.TURN, arm_swap=0)


class RealRobot:
    def __init__(self, send=False, calibration=None, port=None, walker=None, speed_limit=SPEED_LIMIT, realtime=None):
        """send: False uses FakeBoard. True opens the serial port and moves the robot.

        calibration: file written by tools/calibrate.py. With send=True only joints recorded there can move.
        walker: what `walk` uses. None: refuse. HiwonderWalker(...): Hiwonder's gait. 'policy': the policy's
        leg angles, streamed; for a robot held on a stand or a gantry.
        """
        if send and calibration is None:
            raise ValueError('send=True needs a calibration file: run tools/calibrate.py first')
        self.send, self.speed_limit, self.walker = send, speed_limit, walker
        self.realtime = send if realtime is None else realtime
        record = json.loads(Path(calibration).read_text()) if calibration else {'joints': {}}
        self.calibration = record['joints']
        self._time = 0.0
        self.board = Board(port or (SerialPort() if send else FakeBoard(clock=lambda: self._time)))
        self.joints = list(SERVOS)
        model = mujoco.MjModel.from_xml_path(str(ROOT / 'model' / 'ainex.xml'))
        self._imu_axes = model.site('imu').quat
        rotation = np.zeros(9)
        mujoco.mju_quat2Mat(rotation, self._imu_axes)
        self._imu_axes = rotation.reshape(3, 3)
        self.limits, self.convert = {}, {}
        for n, servo in SERVOS.items():
            c = self.calibration.get(n, {})
            zero = c.get('zero', servo.zero)
            sign = c.get('sign', servo.direction * servo.sim_sign)
            self.convert[n] = zero, sign
            low, high = reach(n, zero, sign)
            safe = SAFE.get(n, model.joint(n).range)
            # one servo position of margin, so that rounding never asks for -1 or 1001
            self.limits[n] = (float(max(low + 0.005, safe[0])), float(min(high - 0.005, safe[1])))
        self.clamped = set()  # joints that were asked for more than their limits
        self.on_step = None
        self.policy, self.command, self.leg_control = WalkPolicy(), np.zeros(3), 'joints'
        self.gravity, self.stopped, self.ticks = np.array([0, 0, -1.0]), None, 0
        self._sent, self._imu_seen, self._rest_samples, self._rest_sum, self._check = {}, 0, 0, np.zeros(3), 0
        self.measured = {n: self._read_joint(n) for n in self.joints}
        self.goal = dict(self.measured)     # starting from where the robot is: no jump
        self.target = dict(self.measured)
        self._last_step = math.inf  # the watchdog starts with the first step
        self._closing = threading.Event()
        if self.realtime:
            threading.Thread(target=self._watch, daemon=True).start()

    # commands
    def set_joints(self, angles):
        """Goals in radians, reached at speed_limit at most."""
        for n, angle in angles.items():
            self._allowed(n)
            low, high = self.limits[n]
            if not low <= angle <= high:
                self.clamped.add(n)
            self.goal[n] = float(np.clip(angle, low, high))
        if any(n in LEGS for n in angles):
            self.leg_control = 'joints'

    def walk(self, vx=0.0, vy=0.0, yaw=0.0, heading=None):
        if heading is not None:
            raise ValueError('the robot has no world heading: steer from the camera or integrate the gyro')
        if self.walker is None:
            raise RuntimeError('no walker chosen: pass HiwonderWalker(top_speed) or "policy"')
        self.command[:] = vx, vy, yaw
        if self.walker != 'policy':
            return self.walker.walk(vx, vy, yaw)
        for n in LEGS:
            self._allowed(n)
        if self.leg_control != 'policy':
            if max(abs(self.target[n] - a) for n, a in zip(LEGS, STANCE)) > 0.1:
                raise RuntimeError('bring the legs to the walking stance with set_joints before policy walking')
            if self._rest_samples < REST_SAMPLES:
                raise RuntimeError('let the robot stand still for a second first: advance(1)')
            self.policy.reset()
            self._leg_q, self._leg_v = np.array([self._read_joint(n) for n in LEGS]), np.zeros(12)
            self._leg_time = np.full(12, self.ticks)
            self.leg_control = 'policy'

    def stop(self):
        if self.walker is not None:
            self.walk(0, 0, 0)

    def hold(self, reason='asked to hold'):
        """Stop every servo where it is, torque on."""
        self.board.stop([s.id for s in SERVOS.values()])
        self.stopped = reason

    def resume(self):
        """After a stop: read where the joints are and continue from there."""
        self.measured = {n: self._read_joint(n) for n in self.joints}
        self.goal, self.target = dict(self.measured), dict(self.measured)
        self._sent, self.stopped, self.leg_control = {}, None, 'joints'
        self._last_step = math.inf

    def torque_off(self):
        """All servos go limp. The robot collapses unless somebody holds it."""
        for s in SERVOS.values():
            self.board.torque(s.id, False)
        self.stopped = 'torque is off'

    def torque_on(self):
        for s in SERVOS.values():
            self.board.torque(s.id, True)
        self.resume()

    # readings
    def joints_now(self):
        """All 24 joint angles, read from the servos. Slow on the robot's 115200 baud bus: not for every step."""
        self.measured = {n: self._read_joint(n) for n in self.joints}
        return dict(self.measured)

    def imu(self):
        """Angular velocity (rad/s) and the direction of gravity, both in the body frame."""
        self.board.poll()
        if self.board.imu is None:
            return np.zeros(3), self.gravity.copy()
        acceleration = self._imu_axes @ np.array(self.board.imu[:3])  # in g
        gyro = self._imu_axes @ np.radians(self.board.imu[3:6])
        new, self._imu_seen = self.board.imu_count - self._imu_seen, self.board.imu_count
        size = np.linalg.norm(acceleration)
        if new and self._rest_samples < REST_SAMPLES:  # the start: mean of the accelerometer, robot standing still
            self._rest_samples += 1
            self._rest_sum = self._rest_sum + acceleration
            self.gravity = -self._rest_sum
        elif new:  # complementary filter: the gyro, pulled slowly to the accelerometer. The board reports at 100 Hz
            self.gravity = self.gravity + np.cross(self.gravity, gyro) * new / 100
            if 0.8 < size < 1.2:
                self.gravity += 0.01 * new * (-acceleration / size - self.gravity)
        self.gravity = self.gravity / max(np.linalg.norm(self.gravity), 1e-6)
        return gyro, self.gravity.copy()

    @property
    def tilt(self):
        return math.degrees(math.acos(max(-1.0, min(1.0, -self.gravity[2]))))

    @property
    def fallen(self):
        return self.tilt > 45

    def health(self):
        """Battery voltage and the temperature of every servo."""
        self.board.poll()
        return {'battery': self.board.battery,
                'temperature': {n: self.board.temperature(s.id) for n, s in SERVOS.items()}}

    def close(self):
        self._closing.set()
        self.board.port.close()

    # time
    def step(self):
        """One control step, 0.01 s."""
        if self.stopped:
            raise SafetyStop(self.stopped)
        self._last_step = time.monotonic()
        gyro, gravity = self.imu()
        if self.leg_control == 'policy':
            self._collect_legs()
            for n, a in zip(LEGS, self.policy.act(self.command, gyro, gravity, self._leg_q, self._leg_v)):
                self.goal[n] = float(np.clip(a, *self.limits[n]))
        for n in self.joints:
            fast = self.leg_control == 'policy' and n in LEGS
            step = (SERVO_SPEED / TICKS_PER_RADIAN if fast else self.speed_limit) / RATE
            self.target[n] += float(np.clip(self.goal[n] - self.target[n], -step, step))
        self.ticks += 1
        if self.ticks % SEND_EVERY == 0:
            self._send_targets()
            if self.leg_control == 'policy':  # ask for one leg now, the other one 20 ms later
                side = self.ticks // SEND_EVERY % 2 * 6
                for n in LEGS[side:side + 6]:
                    self.board.ask(READ_POSITION, SERVOS[n].id)
        if self.ticks % 50 == 0:
            self._check_health()
        self._time += 1 / RATE
        if self.realtime:
            wait = self._last_step + 1 / RATE - time.monotonic()
            if wait > 0:
                time.sleep(wait)
        if self.on_step:
            self.on_step(self)

    def advance(self, seconds):
        for _ in range(round(seconds * RATE)):
            self.step()
        if self.leg_control != 'policy':
            self._last_step = math.inf  # nothing is moving: the servos hold, no watchdog needed

    # inside
    def _allowed(self, n):
        if self.send and n not in self.calibration:
            raise PermissionError(f'{n} is not calibrated on this robot: run tools/calibrate.py {n}')

    def _read_joint(self, n):
        ticks = self.board.position(SERVOS[n].id)
        if ticks is None:
            raise ConnectionError(f'{n}: servo {SERVOS[n].id} does not answer')
        return to_radians(n, ticks, *self.convert[n])

    def _collect_legs(self):
        """Take in the leg positions that have arrived. The bus has room for one leg every 20 ms."""
        for k, n in enumerate(LEGS):
            data = self.board.replies.pop((SERVOS[n].id, READ_POSITION), None)
            if data is not None:
                angle = to_radians(n, struct.unpack_from('<h', data)[0], *self.convert[n])
                self._leg_v[k] = (angle - self._leg_q[k]) * RATE / max(1, self.ticks - self._leg_time[k])
                self._leg_q[k], self._leg_time[k] = angle, self.ticks
            elif self.ticks - self._leg_time[k] > 20:
                self.hold(f'{n}: no reading for 0.2 s')
                raise SafetyStop(self.stopped)

    def _send_targets(self):
        changed = {}
        for n, angle in self.target.items():
            if angle == self.measured[n] and n not in self._sent:
                continue  # never commanded: leave the servo alone
            low, high = self.limits[n]
            ticks = to_ticks(n, float(np.clip(angle, low, high)), *self.convert[n])
            if self._sent.get(n) != ticks:
                changed[SERVOS[n].id] = self._sent[n] = ticks
        if changed:
            self.board.move(changed, SEND_EVERY / RATE)

    def _check_health(self):
        if self.board.battery is not None and self.board.battery < MIN_BATTERY:
            self.hold(f'battery at {self.board.battery:.1f} V')
            raise SafetyStop(self.stopped)
        n = self.joints[self._check % len(self.joints)]  # one servo each time: all 24 in 12 s
        self._check += 1
        temperature = self.board.temperature(SERVOS[n].id)
        if temperature is None:
            self.hold(f'{n}: servo {SERVOS[n].id} does not answer')
            raise SafetyStop(self.stopped)
        if temperature > MAX_TEMPERATURE:
            self.hold(f'{n}: servo at {temperature} degrees C')
            raise SafetyStop(self.stopped)

    def _watch(self):
        while not self._closing.wait(0.05):
            if not self.stopped and time.monotonic() - self._last_step > WATCHDOG:
                self.hold(f'no control step for {WATCHDOG} s')


def ros_message(robot, angles, seconds):
    """The same command for Hiwonder's ROS topic /ros_robot_controller/bus_servo/set_position,
    for use while Hiwonder's driver owns the serial port. Needs ROS, so it runs on the robot."""
    from ros_robot_controller.msg import BusServoPosition, SetBusServosPosition
    message = SetBusServosPosition(duration=float(seconds))
    for n, angle in angles.items():
        robot._allowed(n)
        ticks = to_ticks(n, float(np.clip(angle, *robot.limits[n])), *robot.convert[n])
        message.position.append(BusServoPosition(id=SERVOS[n].id, position=ticks))
    return message
