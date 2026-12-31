# 009: Can it follow a line on the floor?

[![Can it follow a line on the floor?](../../docs/images/experiments/009.jpg)](film.mp4)

Click the picture for the film.

**Authors:** Indian School of Space and Robotics (ISSR)

**Model:** ISSR AiNex 0.1.0, MuJoCo 3.14.0, walking policy from AiNexGym

## Question

How closely does the robot follow a line on the floor with its head camera, and which bends can it take?

## Answer

Straight lines, bends and a 90° corner, within about 2 cm on average. It loses a sharp 135° corner every time. Each line was walked 3 times with the 62° view.

## Method

The line is black and 25 mm wide, on a floor with grey squares and the ISSR wordmark every 2 m. The head looks 37° down. Twenty times per second the middle of the line
is found in three bands of a 160 × 120 picture and placed on the floor with the head angles and the
IMU. The robot steers to the nearest seen point at least 0.22 m ahead, at 0.15 m/s, and slows down when that
point lies to the side. When the line goes out of sight, it walks on for 1.6 s and then turns
towards the side where the line was last seen.

Each curve has 3 runs. The robot starts up to 50 mm beside the line and turned up to 15° away from it. The
distance is measured from the middle of the body to the line.

The same task on the robot: Hiwonder's `visual_patrol` node (`ainex_example`, MIT), which also looks for the
line in three bands and steers by the line's place in the picture.

## Reproduce

    python experiments/009-line-following/run.py
    python experiments/009-line-following/demo.py
    python experiments/009-line-following/demo.py --corner
    python experiments/009-line-following/demo.py --live

Seeds 0 to 2 set the starting position.

## Result

| Line | View | Runs completed | Mean distance | Largest distance | Falls |
|---|---|---|---|---|---|
| Straight, 2.5 m | 62° | 3 of 3 | 16 mm | 33 mm | 0 |
| S-bend, radius 0.90 m | 62° | 3 of 3 | 17 mm | 36 mm | 0 |
| S-bend, radius 0.90 m | 120° | 2 of 2 | 46 mm | 81 mm | 0 |
| Half circle, radius 0.70 m | 62° | 3 of 3 | 8 mm | 33 mm | 0 |
| 90° bend, radius 0.35 m | 62° | 3 of 3 | 17 mm | 33 mm | 0 |
| 90° corner | 62° | 3 of 3 | 22 mm | 87 mm | 0 |
| 135° corner | 62° | 0 of 3 | 13 mm | 33 mm | 0 |

At the 135° corner the robot walks to the corner, turns about 70° in the search time and stops before the line
comes back into view ([`clip-corner.mp4`](clip-corner.mp4)).

## How to cite

    Indian School of Space and Robotics (ISSR). Can it follow a line on the floor? ISSR AiNex, experiment 009, 2026.
    https://github.com/issr-labs/ISSR-AiNex-Hiwonder/tree/main/experiments/009-line-following
