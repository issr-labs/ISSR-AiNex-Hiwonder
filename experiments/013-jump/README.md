# 013: How high can it jump?

[![How high can it jump?](../../docs/images/experiments/013.jpg)](clip.mp4)

Click the picture for the film.

**Authors:** Indian School of Space and Robotics (ISSR)

**Model:** ISSR AiNex 0.1.0, MuJoCo 3.14.0

## Question

How far off the floor can the robot jump with its own servos, if it must land standing, and if it may fall?

## Answer

About 31 mm, landing on both feet in 100 of 100 trials. Letting it fall did not get it any higher. Speed, not strength, holds it back: servos twice as fast lift it 67 mm, servos twice as strong only 39 mm.

## Method

The leg servo is a motor with a voltage limit: full torque at rest, falling in a straight line to none at its top speed. The listed
servo (HX-35H) gives 3.43 Nm and 60° in 0.2 s, 5.24 rad/s. The gear inertia at the joint is set to 0.01 kg·m².

A jump is three leg poses after a crouch (push, legs pulled up, landing), their timing and an arm swing, the same for both legs. A search
(cross-entropy method) tried 5,856 jumps in all. The height is that of the lowest point of either foot while the body is within
45° of upright. The best jump is then done 100 times with mass ±3%, servo torque ±5%, floor friction 0.7 to 1.0 and small
differences at the start. Standing means upright within 20° and still 2 s later, with nothing but the feet on the floor.

The robot plays the jump without feedback.

## Reproduce

    python experiments/013-jump/run.py
    python experiments/013-jump/film.py film.mp4

## Result

| Leg servo | Torque, top speed | Gear inertia, kg·m² | Height, landing on its feet | Stood | Height, falling allowed |
|---|---|---|---|---|---|
| Listed servo | 3.43 Nm, 5.2 rad/s | 0.01 | 31 mm | 100 of 100 | 31 mm |
| Listed servo, inertia 0.004 | 3.43 Nm, 5.2 rad/s | 0.004 | 36 mm | 100 of 100 | 38 mm |
| Listed servo, inertia 0.1 | 3.43 Nm, 5.2 rad/s | 0.1 | 0 mm | 92 of 100 | 8 mm |
| Twice the speed | 3.43 Nm, 10.5 rad/s | 0.01 | 67 mm | 100 of 100 | 68 mm |
| Twice the torque | 6.86 Nm, 5.2 rad/s | 0.01 | 39 mm | 100 of 100 | 39 mm |
| Twice both | 6.86 Nm, 10.5 rad/s | 0.01 | 66 mm | 100 of 100 | 82 mm |

Heights are the middle of 100 trials. Much of the height comes from pulling the legs up: with its own servos the robot leaves the floor
at only 0.35 m/s.

## Conditions

MuJoCo simulation. The heights are the best of the jumps tried. Contacts: feet, body and arms with the floor. The gear inertia at the joint sets the
height, so three values are given.

## How to cite

    Indian School of Space and Robotics (ISSR). How high can it jump? ISSR AiNex, experiment 013, 2026.
    https://github.com/issr-labs/ISSR-AiNex-Hiwonder/tree/main/experiments/013-jump
