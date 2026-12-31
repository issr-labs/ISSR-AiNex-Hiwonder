# 003: What must be right for a walk to carry over to the robot?

[![What must be right for a walk to carry over to the robot?](../../docs/images/experiments/003.jpg)](film.mp4)

Click the picture for the film.

**Authors:** Indian School of Space and Robotics (ISSR)

**Model:** ISSR AiNex, MuJoCo 3.14.0. Walking policy: AiNexGym (Apache-2.0)

## Question

Which differences between the simulation and a real AiNex make it fall or walk at the wrong speed?

## Answer

The inertia of the servo gears. At 0.004 kg·m² 12 of 14 walks fell; from 0.01 up none did. It also needs reading its joints: without that all 14 fell within half a second.

## Method

One property is changed at a time. Each setting walks 7 commands (stand, 0.15 and 0.25 m/s forward, 0.10 m/s back,
0.05 m/s left, turn at 0.5 rad/s, forward and turn) from 2 slightly different starts: 14 runs of 10 s. A fall is a tilt
above 45° or a body below 0.13 m. Speed and turn errors are means after the first 2 s of the runs that stayed up.
There is no heading control.

## Reproduce

    python experiments/003-sim-to-robot/run.py            # keeps finished rows; seeds 1 and 2
    python experiments/003-sim-to-robot/clip.py           # clip.mp4
    python experiments/003-sim-to-robot/clip.py --live    # in the viewer

## Result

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

All runs: [results.json](results.json). Film: [clip.mp4](clip.mp4), the 0.15 m/s command with servo inertia 0.004 and
0.1 kg·m². The joint table, the robot interface and the first-day procedure: [SIM-TO-ROBOT.md](../../docs/SIM-TO-ROBOT.md).

## How to cite

    Indian School of Space and Robotics (ISSR). What must be right for a walk to carry over to the robot? ISSR AiNex, experiment 003, 2026.
    https://github.com/issr-labs/ISSR-AiNex-Hiwonder/tree/main/experiments/003-sim-to-robot
