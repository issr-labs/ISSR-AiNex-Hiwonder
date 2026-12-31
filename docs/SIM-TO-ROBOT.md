# From simulation to the robot

The same joint commands run on the MuJoCo model and on an AiNex. Angles are always angles of the model, in radians.

```python
from issr_ainex.robot import SimRobot
from issr_ainex.real import RealRobot

def wave(robot):
    robot.set_joints({'r_sho_pitch': 2.0, 'r_sho_roll': 0.0, 'r_el_yaw': 1.3})
    robot.advance(2)

wave(SimRobot())
wave(RealRobot())                                        # dry run on the software stand-in
wave(RealRobot(send=True, calibration='robot.json'))     # moves a robot
```

`RealRobot` is tested against `FakeBoard`, a software stand-in of the controller board. The packets are byte for byte those
of Hiwonder's own SDK, and that SDK reads the stand-in correctly. These tests check which servo gets which number. Balance is
checked on the robot, step by step, in the first-day procedure below.

## Data flow

```
model angle (rad)
  -> limits of the joint               RealRobot.limits
  -> speed limit, 1.5 rad/s            RealRobot.step, 100 times a second
  -> sign and zero of the servo        servos.py, or robot.json after calibration
  -> servo position, 0 to 1000         1 position = 0.24 degrees
  -> packet AA 55 05 len ... crc8      USB serial, 1,000,000 baud, 50 times a second
  -> controller board (STM32)
  -> servo bus, 115,200 baud           24 bus servos
```

Back from the robot: joint positions, temperatures, battery voltage, and the IMU (acceleration in g, turn rate in
degrees/s), which is turned into the body frame and gives the direction of gravity.

Hiwonder's ROS driver uses the same serial port. Stop it before `RealRobot(send=True)`. While it runs, `ros_message()`
builds the same command for its topic `/ros_robot_controller/bus_servo/set_position`.

## Joints

`Sign` compares the robot angle in Hiwonder's `servo_controller.yaml` with their URDF. `Limits` is what `RealRobot`
sends at most. `Settled` tells whether the sources fix the sign.

| Servo | Joint | Zero | Direction | Sign | Servo reach (rad) | Limits (rad) | Settled |
|---|---|---|---|---|---|---|---|
| 1 | `l_ank_roll` | 500 | + | same | −2.09 to 2.09 | −0.50 to 0.50 | yes |
| 2 | `r_ank_roll` | 500 | + | same | −2.09 to 2.09 | −0.50 to 0.50 | yes |
| 3 | `l_ank_pitch` | 500 | + | same | −2.09 to 2.09 | −0.80 to 1.20 | yes |
| 4 | `r_ank_pitch` | 500 | + | same | −2.09 to 2.09 | −1.20 to 0.80 | yes |
| 5 | `l_knee` | 240 | + | same | −1.01 to 3.18 | −0.05 to 2.00 | yes |
| 6 | `r_knee` | 760 | + | same | −3.18 to 1.01 | −2.00 to 0.05 | yes |
| 7 | `l_hip_pitch` | 500 | + | same | −2.09 to 2.09 | −1.60 to 0.60 | yes |
| 8 | `r_hip_pitch` | 500 | + | same | −2.09 to 2.09 | −0.60 to 1.60 | yes |
| 9 | `l_hip_roll` | 500 | + | same | −2.09 to 2.09 | −0.50 to 0.50 | yes |
| 10 | `r_hip_roll` | 500 | + | same | −2.09 to 2.09 | −0.50 to 0.50 | yes |
| 11 | `l_hip_yaw` | 500 | + | same | −2.09 to 2.09 | −0.60 to 0.60 | **no** |
| 12 | `r_hip_yaw` | 500 | + | same | −2.09 to 2.09 | −0.60 to 0.60 | **no** |
| 13 | `l_sho_pitch` | 875 | − | same | −0.52 to 3.67 | −0.52 to 2.09 | yes |
| 14 | `r_sho_pitch` | 125 | − | **opposite** | −0.52 to 3.67 | −0.52 to 2.09 | yes |
| 15 | `l_sho_roll` | 500 | + | **opposite** | −2.09 to 2.09 | −1.45 to 2.09 | yes |
| 16 | `r_sho_roll` | 500 | + | **opposite** | −2.09 to 2.09 | −2.09 to 1.45 | yes |
| 17 | `l_el_pitch` | 500 | + | same | −2.09 to 2.09 | −2.09 to 2.09 | **no** |
| 18 | `r_el_pitch` | 500 | + | same | −2.09 to 2.09 | −2.09 to 2.09 | **no** |
| 19 | `l_el_yaw` | 500 | + | same | −2.09 to 2.09 | −2.09 to 2.09 | yes |
| 20 | `r_el_yaw` | 500 | + | same | −2.09 to 2.09 | −2.09 to 2.09 | yes |
| 21 | `l_gripper` | 500 | + | same | −2.09 to 2.09 | −2.09 to 2.09 | **no** |
| 22 | `r_gripper` | 500 | + | same | −2.09 to 2.09 | −2.09 to 2.09 | **no** |
| 23 | `head_pan` | 500 | + | **opposite** | −2.09 to 2.09 | −1.57 to 1.57 | yes |
| 24 | `head_tilt` | 500 | + | same | −2.09 to 2.09 | −1.05 to 0.52 | yes |

A model angle becomes a servo position with `zero ± angle × 238.73`. The sign is direction × sign from the table.

### How the signs were found

| Joints | Evidence |
|---|---|
| Hip pitch, knee, ankle pitch | Hiwonder's `init_pose.yaml` gives hip −0.828, knee 1.192, ankle 0.625. On the model that is a flat foot and a trunk leaning 15.0° forward, the `hip_pitch_offset: 15` of their walking file |
| Hip roll, ankle roll | Servo positions recorded in the kick actions of a physical AiNex. On the model the weight is 12 to 13 mm from the middle of the standing foot and the kicking foot is up to 40 mm high. With the signs turned over, the weight is over the kicking foot |
| Shoulder roll: opposite | `init_pose.yaml` (left 1.293, right −1.293) raises both arms on the model. The robot stands with them down: servos 15 and 16 at 830 and 170 |
| Right shoulder pitch: opposite | On the robot, servo 14 at 125 is down, 500 forward, 850 up. The model needs the opposite angle; the left arm agrees. Both arms then reach the same −0.52 to 3.67 rad |
| Elbow yaw | In the recorded greeting the right hand is at 0.41 m, above the shoulder at 0.35 m. With the sign turned over it is at 0.26 m |
| Head pan: opposite | Hiwonder's code notes 125 as right, and its tracking lowers the position for an object on the right. In the URDF, right is positive |
| Head tilt | Hiwonder's code notes 250 as down. In the URDF, up is positive |
| Elbow pitch: open | In the URDF a mirrored pose has equal left and right angles. `init_pose.yaml` has −0.10 and +0.10, so if that pose is symmetric, one side runs opposite. It does not say which. The recorded actions keep both at 500 |
| Hip yaw, grippers: open | The recorded actions keep the hips at 500. Nothing found shows which way a gripper opens |

Sources: [Hiwonder/ainex](https://github.com/Hiwonder/ainex) (MIT), and the action files and notes from a physical
AiNex in [jhanhrndz/ainex-voice-ai](https://github.com/jhanhrndz/ainex-voice-ai) (MIT, commit `2769800a`). Another
robot can have servo horns fitted differently, so calibration covers all 24 joints, settled or not.

## Safety

| Guard | What it does |
|---|---|
| Dry run | Default. `send=True` needs a calibration file |
| Calibration | A joint that is not in the file raises an error and does not move |
| Start | Goals begin at the measured positions, so connecting moves nothing |
| Limits | Every angle is clamped; `robot.clamped` lists the joints |
| Speed | 1.5 rad/s for `set_joints`; the servo can do about 5.2 |
| Watchdog | No control step for 0.3 s during a movement: the servos stop where they are, torque on |
| Temperature | One servo is read every 0.5 s, all 24 in 12 s. Above 65 °C: stop and hold |
| Battery | Below 9.9 V: stop and hold |
| Silent servo | Stop and hold |
| `hold()` | Stops every servo, torque on. `resume()` continues from the measured positions |
| `torque_off()` | All servos go limp and the robot collapses. Hold it first |

65 °C, 9.9 V and 1.5 rad/s are ISSR's choices.

## Walking on the robot

| Way | How | Use |
|---|---|---|
| Hiwonder's walking | `RealRobot(walker=HiwonderWalker(top_speed))`, on the robot, with ROS | First choice. It is the gait the robot ships with |
| Trained policy | `RealRobot(walker='policy')` streams 12 leg angles at 50 Hz | On a stand first, then on the floor with a person holding the robot |

`top_speed` is the forward speed measured on that robot at a 0.02 m stride. Hiwonder's service takes strides, not m/s.

The policy asks for 12 joint readings 100 times a second. The servo bus carries 11.5 bytes per ms: 12 commands take
about 10 ms and 12 readings about 15 ms (calculated, 10 and 14 bytes each). Both do not fit into 20 ms, so `RealRobot`
reads one leg every 20 ms, about 18 ms of bus time together with the commands. Whether the board keeps this pace has to
be measured. A leg joint without a reading for 0.2 s stops the robot.

`tests/test_real.py` puts the MuJoCo robot behind the packets: `RealRobot` sees only servo positions, accelerometer and
gyro, and walks it forward, backward and in a curve for 10 s without a fall. Its tilt estimate stays within 4°.

## How close the simulation is

Walking in simulation, one property changed at a time: 7 commands, 2 starts, 10 s each (experiment 003, 448 runs).

- **Servo inertia (armature) matters most.** At 0.004 kg·m², 12 of 14 walks fall. From 0.01 upward none fall, but at
  0.02 the speed error is three times that at 0.1. Together with the other differences, 0.02 falls in all 14 and 0.1
  in none (C). The real value is unknown.
- **The policy needs joint readings.** With the last command in their place all 14 walks fall within half a second.
  One leg every 20 ms is enough if the readings arrive fresh (C). Readings 20 ms old, with the other differences,
  give 7 falls in 14 (B).
- Delay is harmless up to 20 ms; at 40 ms 1 of 14 falls. Torque is enough down to 2.0 N·m; at 1.5 N·m 3 of 14 fall.
- Rounding, 50 Hz commands, floor friction 0.3 to 1.2, IMU noise and 2.45 kg cause no falls.
- Turning is off in the reference already: a mean error of 0.19 rad/s at commands of 0.4 and 0.5 rad/s.

| Difference | Setting | Falls | Speed error (m/s) | Turn error (rad/s) | Time at torque limit |
|---|---|---|---|---|---|
| None | simulation as trained | 0 of 14 | 0.029 | 0.188 | 11% |
| Servo | positions rounded to 0.24 deg | 0 of 14 | 0.029 | 0.186 | 11% |
| Servo | commands at 50 Hz | 0 of 14 | 0.033 | 0.217 | 8% |
| Delay | 10 ms | 0 of 14 | 0.033 | 0.149 | 10% |
| Delay | 20 ms | 0 of 14 | 0.032 | 0.115 | 17% |
| Delay | 40 ms | 1 of 14 | 0.064 | 0.166 | 35% |
| Joint readings | joint readings at 50 Hz, 20 ms old | 0 of 14 | 0.048 | 0.169 | 26% |
| Joint readings | one leg every 20 ms, in turn | 0 of 14 | 0.032 | 0.139 | 18% |
| Joint readings | none: servo model in their place | 0 of 14 | 0.044 | 0.256 | 10% |
| Joint readings | none: last command in their place | 14 of 14 | – | – | – |
| Servo inertia | 0.004 kg·m² | 12 of 14 | 0.294 | – | 36% |
| Servo inertia | 0.01 kg·m² | 0 of 14 | 0.126 | 0.546 | 32% |
| Servo inertia | 0.02 kg·m² | 0 of 14 | 0.091 | 0.320 | 24% |
| Servo inertia | 0.05 kg·m² | 0 of 14 | 0.037 | 0.290 | 13% |
| Servo inertia | 0.15 kg·m² | 0 of 14 | 0.025 | 0.185 | 13% |
| Torque limit | 3.43 N·m | 0 of 14 | 0.027 | 0.192 | 16% |
| Torque limit | 2.5 N·m | 0 of 14 | 0.023 | 0.203 | 24% |
| Torque limit | 2 N·m | 0 of 14 | 0.027 | 0.210 | 31% |
| Torque limit | 1.5 N·m | 3 of 14 | 0.058 | 0.250 | 40% |
| Weak servos | gains and torque at 70% | 0 of 14 | 0.026 | 0.194 | 13% |
| Floor friction | 0.3 | 0 of 14 | 0.029 | 0.162 | 11% |
| Floor friction | 0.5 | 0 of 14 | 0.029 | 0.178 | 11% |
| Floor friction | 1.2 | 0 of 14 | 0.029 | 0.192 | 11% |
| IMU | noise 0.2 rad/s and 0.05 g | 0 of 14 | 0.030 | 0.187 | 13% |
| IMU | noise twice as large | 0 of 14 | 0.032 | 0.189 | 17% |
| IMU | mounted 3 deg off | 0 of 14 | 0.049 | 0.220 | 9% |
| Mass | 2.45 kg | 0 of 14 | 0.030 | 0.190 | 11% |
| Together | A: rounding, 50 Hz, 3.43 N·m | 0 of 14 | 0.029 | 0.191 | 12% |
| Together | B: A, 10 ms delay, readings 20 ms old, IMU noise, 2.45 kg | 7 of 14 | 0.080 | 0.194 | 34% |
| Together | B with servo inertia 0.02 | 14 of 14 | – | – | – |
| Together | C: B, but one leg read every 20 ms | 0 of 14 | 0.043 | 0.119 | 26% |
| Together | C with servo inertia 0.02 | 14 of 14 | – | – | – |

## What carries over

| Demonstrations | Carries over directly | Calibrate first | Measure first |
|---|---|---|---|
| Actions, greeting, pose imitation, teleoperation | Joint angles, timing | Arm signs and zeros, elbow pitch | – |
| Colour tracking | Detection code, head control | Head signs and zeros | Camera view angle, colours under the room's light |
| Walking, turning, line following | Steering logic, camera code | All leg joints | Servo inertia and gains, floor friction, walking speed |
| Ball kick | Finding the ball, the approach | Leg joints | Servo inertia, ball weight, walking speed |
| Gait optimisation, push test | Method, scoring | Leg joints | Servo inertia, torque, friction |
| Steps, hurdle | Sequence of poses | Leg joints | Servo torque under load, friction |
| Pick and place, sorting, carrying | Order of moves, arm kinematics | Arms, grippers | Gripper force and friction, camera view angle |

## Measure on the robot, in this order

1. **Servo inertia (armature).** Hang a leg free, command a step of 10°, record the servo position as fast as the bus
   allows, and fit armature and gains so that the model's joint follows the same curve.
2. **Delay.** Time from command to first movement, in the same recording.
3. **Torque under load.** Hold known weights on a lever at the knee and ankle.
4. **Floor friction.** Pull the standing robot by a spring scale until it slides.
5. **Mass**, with battery, on a kitchen scale.
6. **Walking speed** of Hiwonder's gait at a 0.02 m stride, over 1 m, ten times.
7. **Camera view angle**, from a ruler at a known distance.

## First day with a robot

1. `python -m pytest -q tests/test_real.py`, then `python tools/calibrate.py --dry-run --yes`.
2. Hang the robot on a stand, feet off the floor, arms free, one person at the power switch. Battery charged.
3. Stop Hiwonder's ROS driver so that the serial port `/dev/rrc` is free.
4. `python tools/calibrate.py robot.json`. Each joint moves 5° and back; answer whether it went the way it says. Look
   hardest at hip yaw, elbow pitch and the grippers.
5. Standing still: `robot.imu()` must give gravity (0, 0, −1) within 0.05. If not, the IMU axes differ from the URDF:
   do not walk.
6. Still on the stand: move the head, then one arm, then one leg, at `speed_limit=0.5`. Watch `robot.health()`.
7. Compare `robot.joints_now()` with the model after every pose. Every joint must be within 2°.
8. On the floor, holding the robot: the walking stance, for one minute, starting with `robot.advance(1)` standing still,
   which finds the direction of gravity. Then Hiwonder's walking.
9. Measure the list above, put the values in the model, and rerun experiment 003. The trained policy walks on the
   floor only after that.
