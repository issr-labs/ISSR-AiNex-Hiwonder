# 007: How fast can a ball move before it loses sight of it?

[![How fast can a ball move before it loses sight of it?](../../docs/images/experiments/007.jpg)](film.mp4)

Click the picture for the film.

**Authors:** Indian School of Space and Robotics (ISSR)

**Model:** ISSR AiNex 0.1.0, MuJoCo 3.14.0, walking policy from AiNexGym

## Question

How fast can a red ball move, and how dark can the room be, before the robot loses it?

## Answer

With the head alone it still follows a ball at 320° a second, though 23° behind. At 40° a second it is within half a degree. It goes blind when the light drops to 10%, and when the ball circles it faster than it can turn.

## Method

The head camera gives 20 pictures per second at 160 × 120. The red patch is found by colour (HSV
threshold, largest patch, enclosing circle). Its direction is added to the head servo angles, and the
head is sent there with 0.1 s of prediction. When the head is turned more than 20°, the walking
policy turns the body.

The ball (70 mm wide) moves 1 m away: from side to side over ±40°, or in a circle around the robot.
The speed is the highest angle per second seen from the robot. The error is the true angle between the
middle of the camera and the ball. Each row has 3 runs of 10 s (20 s for the circle), and the first
second is not scored. The camera view is 62° wide unless stated.
The floor has grey squares and the ISSR wordmark every 2 m; the robot sees both.

The same task on the robot: Hiwonder's `color_track` node (`ainex_example`, MIT), which steers head
servos 23 and 24 from a 160 × 120 picture. The picture size and the enclosing circle follow it.

## Reproduce

    python experiments/007-colour-tracking/run.py
    python experiments/007-colour-tracking/demo.py
    python experiments/007-colour-tracking/demo.py --fast
    python experiments/007-colour-tracking/demo.py --dark
    python experiments/007-colour-tracking/demo.py --live

Seeds 0 to 2 set the starting phase of the swing, or the starting angle and direction of the circle.

## Result

Head only, full light:

| Ball speed | Mean error | 95% of the time below | Pictures without the ball |
|---|---|---|---|
| 20°/s | 0.3° | 0.6° | 0% |
| 40°/s | 0.5° | 1.0° | 0% |
| 80°/s | 1.4° | 2.2° | 0% |
| 120°/s | 2.9° | 4.5° | 0% |
| 160°/s | 5.0° | 7.6° | 0% |
| 240°/s | 11.3° | 16.5° | 0% |
| 320°/s | 22.6° | 31.8° | 0% |

Head only, 40°/s, less light:

| Light | Mean error | 95% of the time below | Pictures without the ball |
|---|---|---|---|
| 50% | 0.5° | 1.0° | 0% |
| 20% | 0.5° | 1.0° | 0% |
| 10% | ball lost | – | 100% |
| 5% | ball lost | – | 100% |

The films use the brighter ISSR arena. There the robot still follows the ball at 10% light (1 to 7% of the pictures without the ball,
3 runs) and loses it at 7% and below.

Head and body, ball circling the robot:

| Ball speed | Mean error | 95% of the time below | Pictures without the ball |
|---|---|---|---|
| 10°/s | 0.6° | 1.6° | 0% |
| 20°/s | 0.4° | 0.9° | 0% |
| 30°/s | ball lost | – | 57% |

Head only, 120° wide view:

| Ball speed | Mean error | 95% of the time below | Pictures without the ball |
|---|---|---|---|
| 40°/s | 0.6° | 1.2° | 0% |
| 160°/s | 5.0° | 7.6° | 0% |
| 320°/s | 22.6° | 31.9° | 0% |

No falls in 51 runs.

Two causes of loss, one film each:

- [`clip-dark.mp4`](clip-dark.mp4): at 5% light in the arena the red patch is darker than the colour threshold (25 of 255).
- [`clip-fast.mp4`](clip-fast.mp4): the body turns at 17°/s. At 30°/s the ball gains on it until the neck reaches its 90° limit.

## How to cite

    Indian School of Space and Robotics (ISSR). How fast can a ball move before it loses sight of it? ISSR AiNex, experiment 007, 2026.
    https://github.com/issr-labs/ISSR-AiNex-Hiwonder/tree/main/experiments/007-colour-tracking
