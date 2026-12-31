# 014: What would it need to do a backflip?

[![What would it need to do a backflip?](../../docs/images/experiments/014.jpg)](clip.mp4)

Click the picture for the film.

**Authors:** Indian School of Space and Robotics (ISSR)

**Model:** ISSR AiNex 0.1.0, MuJoCo 3.14.0

## Question

How strong and fast must the leg servos be for a standing backflip that lands on its feet?

## Answer

Much stronger leg servos. With its own the best move found never turned over. With servos 5 times as strong and as fast, 17 Nm and 26 rad/s, it turned over and landed on its feet in 44 of 100 trials: possible, but not reliable.

## Method

The leg servo is a motor with a voltage limit: full torque at rest, falling in a straight line to none at its top speed. The listed
servo (HX-35H) gives 3.43 Nm and 60° in 0.2 s, 5.24 rad/s. The gear inertia at the joint is set to 0.01 kg·m².

Torque and top speed are multiplied by the same number; the robot's weight stays the same. For each strength a search tried moves of
four leg poses, their timing and an arm swing, 3,648 in all. A second search near the best move scored each move on six
trials with random differences. The best move is then done 100 times with the differences of [experiment 013](../013-jump/).

Landed means: at least 306° of backward turn in the air, only the feet touch the floor, and the robot stands still at the end.

## Reproduce

    python experiments/014-backflip/run.py
    python experiments/014-backflip/run.py --again 5 4.5 --seconds 110
    python experiments/014-backflip/film.py film.mp4

## Result

| Leg servos | Torque, top speed | Takeoff speed | In the air | Backward turn | Landed (95% interval) |
|---|---|---|---|---|---|
| 1 times | 3.4 Nm, 5 rad/s | -0.42 m/s | 74 ms | 116° | 0 of 100 (0 to 4%) |
| 1.5 times | 5.2 Nm, 8 rad/s | 0.58 m/s | 200 ms | 93° | 0 of 100 (0 to 4%) |
| 2 times | 6.9 Nm, 10 rad/s | 0.95 m/s | 202 ms | 220° | 0 of 100 (0 to 4%) |
| 2.5 times | 8.6 Nm, 13 rad/s | 1.39 m/s | 249 ms | 265° | 0 of 100 (0 to 4%) |
| 3 times | 10.3 Nm, 16 rad/s | 1.32 m/s | 244 ms | 265° | 0 of 100 (0 to 4%) |
| 4 times | 13.7 Nm, 21 rad/s | 1.88 m/s | 354 ms | 265° | 0 of 100 (0 to 4%) |
| 4.5 times | 15.4 Nm, 24 rad/s | 1.96 m/s | 432 ms | 264° | 4 of 100 (1 to 10%) |
| 5 times | 17.1 Nm, 26 rad/s | 2.16 m/s | 466 ms | 356° | 44 of 100 (34 to 54%) |

Takeoff speed, time and turn are the middle of 100 trials; the turn also counts what happens after the first touch.

## Conditions

MuJoCo simulation. The results are the best of the moves tried, with more search time at 4.5 and 5 times. Robot weight 2.35 kg for every servo.
The move is played without feedback. Contacts: feet, body and arms with the floor.

## How to cite

    Indian School of Space and Robotics (ISSR). What would it need to do a backflip? ISSR AiNex, experiment 014, 2026.
    https://github.com/issr-labs/ISSR-AiNex-Hiwonder/tree/main/experiments/014-backflip
