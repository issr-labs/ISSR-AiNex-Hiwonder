# 006: Can it dance, climb a step and cross a hurdle?

[![Can it dance, climb a step and cross a hurdle?](../../docs/images/experiments/006.jpg)](film.mp4)

Click the picture for the film.

**Authors:** Indian School of Space and Robotics (ISSR)

**Model:** ISSR AiNex, MuJoCo 3.14.0. Leg inverse kinematics: `issr_ainex/gait.py`

Film: [`clip.mp4`](clip.mp4)

## Question

Do keyframe actions keep the robot in balance, and how high a step or hurdle can it cross with slow, planned steps?

## Answer

It waves, bows, squats and dances without a fall in 40 tries. It climbs a 25 mm step and crosses a 15 mm bar in 5 of 5 tries each. At 20 mm the shin of the second leg hits the bar.

## Method

Actions: wave, bow, squat and a dance, written as keyframes (`moves.py`) with a smooth start and stop at each.
10 trials each, floor friction 0.4 to 1.2, start angles up to 0.03 rad off. No balance feedback.

Step and hurdle: the body moves over one foot before the other leaves the floor; both arms are held out. Two short steps
bring the toes 5 mm before the obstacle, then one foot follows the other. The step is a platform 0.5 m deep, the hurdle
a fixed bar 10 mm deep. 5 trials per height, friction 0.6 to 1.2, start position up to 4 mm off. The height rises by 5 mm.
A pass: both feet flat on the platform with at most 5 mm of heel over the edge, or on the floor behind the bar, body
within 15° of upright. The highest height is the last one with 5 passes of 5.

## Reproduce

    python experiments/006-actions-and-steps/run.py     # all parts, seed 6
    python experiments/006-actions-and-steps/demo.py    # clip.mp4; --live, --live step, --live hurdle for the viewer

## Result

| Action | Length | Falls | Largest foot slide |
|---|---|---|---|
| Wave | 4.8 s | 0 of 10 | 5.6 mm |
| Bow | 4.0 s | 0 of 10 | 5.2 mm |
| Squat, twice | 7.4 s | 0 of 10 | 5.1 mm |
| Dance | 9.4 s | 0 of 10 | 5.2 mm |

| Height | Step | Hurdle |
|---|---|---|
| 10 mm | 5 of 5 | 5 of 5 |
| 15 mm | 5 of 5 | **5 of 5** |
| 20 mm | 5 of 5 | 0 of 5 |
| 25 mm | **5 of 5** | 0 of 5 |
| 30 mm | 4 of 5 | |
| 35 mm | 0 of 5 | |

Highest step: 25 mm. Highest hurdle: 15 mm; a foot touched the bar in 3 of the 10 passes.
At 20 mm the shin of the second leg hits the bar as that leg lifts, and the robot goes over. At 35 mm the second leg is
too short: the ankle would have to be 186 mm or more from the hip.

## How to cite

    Indian School of Space and Robotics (ISSR). Can it dance, climb a step and cross a hurdle? ISSR AiNex, experiment 006, 2026.
    https://github.com/issr-labs/ISSR-AiNex-Hiwonder/tree/main/experiments/006-actions-and-steps
