# 015: One leg motor dies while walking. Does it fall?

[![One leg motor dies while walking. Does it fall?](../../docs/images/experiments/015.jpg)](clip.mp4)

Click the picture for the film.

**Authors:** Indian School of Space and Robotics (ISSR)

**Model:** ISSR AiNex 0.1.0, MuJoCo 3.14.0, walking policy from AiNexGym

## Question

Which leg servo can fail during walking without a fall, and does it help to stop at once?

## Answer

Mostly yes, if the motor goes limp: 89 falls in 120 trials. Without the sideways hip motor, the knee or the forward ankle motor it fell at least 9 times in 10; without the hip turning motor never. Two things help: stopping at once (29 falls in place of 89) and a motor that locks instead of going limp (11 in place of 89).

## Method

The robot walks at 0.15 m/s with the policy of [experiment 004](../004-walking/). After 3 to 4 s one leg servo fails. **Limp:** it gives no
torque. **Stuck:** the joint does not move any more (it gives way by up to about 5° at first). In half the trials the robot walks on as if
nothing had happened; in the other half it is told to stand 0.1 s later. It is watched for 5 s. Each number is from 20 trials, half with the
left and half with the right leg, with random start pose, floor friction (0.6 to 1.2) and moment of failure.

Fall: tilt above 45° or body below 0.13 m.

## Reproduce

    python experiments/015-dead-motor/run.py
    python experiments/015-dead-motor/film.py film.mp4

## Result

Falls:

| Dead servo | Limp, walks on | Limp, stops | Stuck, walks on | Stuck, stops |
|---|---|---|---|---|
| Hip, turning | 0 of 20 | 0 of 20 | 0 of 20 | 0 of 20 |
| Hip, sideways | 20 of 20 | 4 of 20 | 0 of 20 | 0 of 20 |
| Hip, forward | 13 of 20 | 4 of 20 | 3 of 20 | 0 of 20 |
| Knee | 20 of 20 | 8 of 20 | 6 of 20 | 2 of 20 |
| Ankle, forward | 20 of 20 | 6 of 20 | 2 of 20 | 0 of 20 |
| Ankle, sideways | 16 of 20 | 7 of 20 | 0 of 20 | 0 of 20 |
| All six | 89 of 120 | 29 of 120 | 11 of 120 | 2 of 120 |

Without a failure: 0 of 20 fell walking on, 0 of 20 after stopping. With 0 falls in 20 the true rate can still be up to 17%
(95% interval); with 20 in 20 it is at least 83%.

## Conditions

MuJoCo simulation, 0.15 m/s, flat floor. The policy was trained with 12 working motors. Friction in a limp joint: 0.02 Nm.

## How to cite

    Indian School of Space and Robotics (ISSR). One leg motor dies while walking. Does it fall? ISSR AiNex, experiment 015, 2026.
    https://github.com/issr-labs/ISSR-AiNex-Hiwonder/tree/main/experiments/015-dead-motor
