# 017: Which servo does a robot this size need?

**Authors:** Indian School of Space and Robotics (ISSR)

**Model:** ISSR AiNex 0.1.0, MuJoCo 3.14.0, walking policy from AiNexGym

## Question

How much torque and speed does each leg joint of a 2.35 kg humanoid use when it stands, squats, walks, turns and kicks?

## Answer

For slow squats 1.1 Nm is enough. Walking averages 1.1 to 2.6 Nm at each leg joint, with peaks at the 4 Nm limit, and joints turn at up to about 3.9 rad/s. In [experiment 003](../003-sim-to-robot/) the same walking still worked with servos limited to 2 Nm, and began to fall at 1.5 Nm.

## Method

One run of 10 s for standing, walking and turning, three squats, one kick (that of [experiment 008](../008-ball-kick/)).
Torque and speed of all 12 leg joints are read 500 times a second. Each table shows the higher of left and right.

The torque limit is 4 Nm and the gear inertia 0.1 kg·m², as the walking policy was trained; the listed servo gives 3.43 Nm.
The policy drives the servos hard because it may: the numbers say what it used, not the least that would do. The least is
in experiment 003.

## Reproduce

    python experiments/017-servo-load/run.py

## Result

Average (RMS) torque in Nm, which heats the servo:

| Joint | Stand | Squat, 1 s down, 1 s up | Walk 0.15 m/s | Walk 0.25 m/s | Turn 0.5 rad/s | Kick |
|---|---|---|---|---|---|---|
| Hip, turning | 3.8 | 0.4 | 2.6 | 2.5 | 2.1 | 0.6 |
| Hip, sideways | 2.2 | 0.5 | 1.1 | 1.4 | 1.1 | 0.9 |
| Hip, forward | 3.4 | 0.3 | 2.5 | 2.6 | 1.8 | 1.8 |
| Knee | 2.5 | 0.7 | 2.6 | 2.6 | 2.4 | 1.2 |
| Ankle, forward | 1.3 | 0.3 | 2.1 | 2.4 | 1.7 | 2.4 |
| Ankle, sideways | 1.5 | 0.2 | 1.8 | 1.6 | 1.9 | 0.8 |

Torque not passed 95% of the time, in Nm:

| Joint | Stand | Squat, 1 s down, 1 s up | Walk 0.15 m/s | Walk 0.25 m/s | Turn 0.5 rad/s | Kick |
|---|---|---|---|---|---|---|
| Hip, turning | 4.0 | 0.6 | 4.0 | 4.0 | 3.9 | 1.6 |
| Hip, sideways | 3.1 | 1.1 | 2.0 | 2.4 | 2.4 | 1.4 |
| Hip, forward | 4.0 | 0.5 | 4.0 | 4.0 | 4.0 | 4.0 |
| Knee | 3.6 | 1.1 | 4.0 | 4.0 | 4.0 | 2.1 |
| Ankle, forward | 2.1 | 0.5 | 4.0 | 4.0 | 4.0 | 4.0 |
| Ankle, sideways | 2.2 | 0.5 | 3.8 | 3.4 | 3.7 | 1.4 |

Joint speed not passed 95% of the time, in rad/s:

| Joint | Stand | Squat, 1 s down, 1 s up | Walk 0.15 m/s | Walk 0.25 m/s | Turn 0.5 rad/s | Kick |
|---|---|---|---|---|---|---|
| Hip, turning | 0.2 | 0.4 | 0.4 | 0.5 | 0.7 | 1.0 |
| Hip, sideways | 0.1 | 0.1 | 0.3 | 0.4 | 0.3 | 0.8 |
| Hip, forward | 0.2 | 0.7 | 3.4 | 3.9 | 2.5 | 3.3 |
| Knee | 0.1 | 1.5 | 3.3 | 3.4 | 3.1 | 1.9 |
| Ankle, forward | 0.1 | 0.7 | 2.6 | 3.4 | 1.2 | 4.4 |
| Ankle, sideways | 0.1 | 0.1 | 2.0 | 1.5 | 2.5 | 0.8 |

- Standing still with the walking policy is the hardest on the servos: 3.8 Nm on average at the hip turning joint, because the
  policy makes the force reverse about 100 times a second while the joint moves less than 1°. Holding a pose needs far
  less. Switch the policy off when the robot stands.
- Walking at 0.15 m/s one leg joint spends 35% of the time above 3.43 Nm.

## Conditions

MuJoCo simulation, one run for each task, one policy, gear inertia 0.1 kg·m².

## How to cite

    Indian School of Space and Robotics (ISSR). Which servo does a robot this size need? ISSR AiNex, experiment 017, 2026.
    https://github.com/issr-labs/ISSR-AiNex-Hiwonder/tree/main/experiments/017-servo-load
