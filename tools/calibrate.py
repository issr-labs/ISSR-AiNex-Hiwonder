# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Record the zero position and direction of each servo on one physical AiNex.

    python tools/calibrate.py --dry-run --yes        # rehearse against the software stand-in
    python tools/calibrate.py robot.json             # all 24 joints
    python tools/calibrate.py robot.json r_sho_roll  # some joints

Hang the robot on a stand with its feet off the floor and its arms free, stop Hiwonder's ROS driver, and keep
a hand on the power switch. Each joint moves 5 degrees and back in one second. Enter skips a joint.
"""
import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from issr_ainex.real import Board, FakeBoard, SerialPort  # noqa: E402
from issr_ainex.servos import SERVOS, TICKS_PER_RADIAN  # noqa: E402

MOVE = 21       # servo positions, 5 degrees
MAX_TRIM = 60   # servo positions a zero may differ from Hiwonder's table

# What a growing model angle looks like, for a robot standing with its arms down. From the model's joint axes.
POSITIVE = {
    'hip_yaw': 'the toes turn to the robot\'s right', 'hip_roll': 'the foot moves to the robot\'s right',
    'l_hip_pitch': 'the thigh moves back', 'r_hip_pitch': 'the thigh moves forward',
    'l_knee': 'the knee bends more', 'r_knee': 'the knee straightens',
    'l_ank_pitch': 'the toes lift', 'r_ank_pitch': 'the toes drop',
    'ank_roll': 'the sole tips so that its left edge lifts',
    'sho_pitch': 'the arm swings forward', 'l_sho_roll': 'the arm lifts away from the body',
    'r_sho_roll': 'the arm moves towards the body',
    'el_pitch': 'with the elbow bent, the forearm swings outwards',
    'l_el_yaw': 'the elbow straightens', 'r_el_yaw': 'the elbow bends more',
    'l_gripper': 'the fingers close', 'r_gripper': 'the fingers open',
    'head_pan': 'the head turns to the robot\'s right', 'head_tilt': 'the head looks up',
}


def describe(joint):
    return POSITIVE.get(joint) or POSITIVE[joint[2:]]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('file', nargs='?', type=Path, default=Path('robot.json'))
    parser.add_argument('joints', nargs='*', help='default: all')
    parser.add_argument('--device', default='/dev/rrc')
    parser.add_argument('--dry-run', action='store_true', help='use the stand-in board; writes no file')
    parser.add_argument('--yes', action='store_true', help='dry run only: answer yes everywhere')
    args = parser.parse_args()
    if args.yes and not args.dry_run:
        parser.error('--yes works only with --dry-run')
    unknown = [n for n in args.joints if n not in SERVOS]
    if unknown:
        parser.error(f'unknown joints: {", ".join(unknown)}')

    board = Board(FakeBoard() if args.dry_run else SerialPort(args.device))
    record = {'joints': {}}
    if args.file.exists() and not args.dry_run:
        record = json.loads(args.file.read_text())
    ask = (lambda q: print(q) or 'y') if args.yes else input
    if ask('Feet off the floor, arms free, hand on the power switch? [y/n] ').strip().lower() != 'y':
        sys.exit('Nothing was moved.')

    for joint in args.joints or SERVOS:
        servo = SERVOS[joint]
        start = board.position(servo.id)
        if start is None:
            print(f'{joint}: servo {servo.id} does not answer, skipped')
            continue
        expected = servo.direction * servo.sim_sign
        step = MOVE if start + expected * MOVE in range(0, 1001) else -MOVE
        print(f'\n{joint}, servo {servo.id}, now at {start}. Watch it.')
        try:
            board.move({servo.id: start + expected * step}, 1.0)
            time.sleep(0.05 if args.dry_run else 1.3)
        finally:
            board.move({servo.id: start}, 1.0)
        time.sleep(0.05 if args.dry_run else 1.3)
        opposite = '' if step > 0 else ' the opposite of this:'
        answer = ask(f'  Did it first do{opposite} "{describe(joint)}"? [y/n, Enter skips] ').strip().lower()
        if answer not in ('y', 'n'):
            continue
        sign = expected if answer == 'y' else -expected
        trim = 0 if args.yes else ask('  Degrees the joint is off the model at zero, + in the direction above [0]: ').strip()
        zero = servo.zero + sign * round(float(trim or 0) * TICKS_PER_RADIAN * 3.141592653589793 / 180)
        if abs(zero - servo.zero) > MAX_TRIM:
            print(f'  {zero - servo.zero} positions from the table is too far, skipped. Refit the servo horn.')
            continue
        record['joints'][joint] = {'zero': zero, 'sign': sign, 'as_expected': answer == 'y',
                                   'time': time.strftime('%Y-%m-%d %H:%M')}
        if not args.dry_run:
            args.file.write_text(json.dumps(record, indent=1) + '\n')
    board.port.close()
    done = record['joints']
    print(f'\n{len(done)} of 24 joints recorded{"" if args.dry_run else " in " + str(args.file)}.')
    turned = [n for n, c in done.items() if not c['as_expected']]
    if turned:
        print('Different from the table in servos.py:', ', '.join(turned))


if __name__ == '__main__':
    main()
