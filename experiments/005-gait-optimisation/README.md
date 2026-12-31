# 005: How fast can it walk?

[![How fast can it walk?](../../docs/images/experiments/005.jpg)](film.mp4)

Click the picture for the film.

**Authors:** Indian School of Space and Robotics (ISSR)

**Model:** ISSR AiNex, MuJoCo 3.14.0. Gait: `issr_ainex/gait.py`, written by ISSR, no learning.

Film: [`clip.mp4`](clip.mp4)

## Question

Which step length, period and foot lift make the robot walk fastest without falling, and how does that compare with
Hiwonder's own walking numbers and with the trained policy of [004](../004-walking/)?

## Answer

0.13 to 0.25 m/s, depending on the inertia of the servo gears. The fastest gait: 30 mm steps, one every 0.2 s, feet lifted 20 mm. With the servos held to their listed 3.43 Nm it reached 0.24 m/s.

## Method

The gait draws the path of each foot and the sideways sway of the body. Leg inverse kinematics turns them into 12 joint
angles, 100 times per second. The feet turn a little to hold the heading; no other sensor is used.

1. Grid: 5 step lengths (20 to 60 mm), 5 periods (0.4 to 1.5 s), 3 lifts (10 to 30 mm). 75 gaits, one trial each.
2. Refine: the 5 fastest, each with 4 sways and 3 hip heights. 60 trials.
3. Test: the fastest version of each of the 5, 20 trials of 7.5 s, floor friction 0.4 to 1.2, random start direction and
   start angles. Speed is measured over the last 6 s. The chosen gait is the fastest that never fell.

Hiwonder's numbers: period 1.5 s, lift 15 mm, sway 35 mm, hip drop 25 mm, body lean 15° (`walking_param_sim.yaml`), run
through ISSR's gait with a step length of 20 mm set by ISSR.

## Reproduce

    python experiments/005-gait-optimisation/run.py     # all parts in order, seed 5, about 15 minutes
    python experiments/005-gait-optimisation/inertia.py # servo inertia, about 1 minute
    python experiments/005-gait-optimisation/demo.py    # clip.mp4, or --live for the viewer

## Result

Grid: 18 of 75 gaits fell. Refine: 15 of 60 fell.

| Gait | Step | Period | Lift | Sway | Hip drop | Falls | Speed | Worst tilt |
|---|---|---|---|---|---|---|---|---|
| **ISSR, chosen** | 30 mm | 0.4 s | 20 mm | 10 mm | 35 mm | 0 of 20 | **0.253 m/s** | 8.5° |
| ISSR 2 | 60 mm | 0.8 s | 10 mm | 30 mm | 20 mm | 2 of 20 | 0.225 m/s | fell |
| ISSR 3 | 60 mm | 0.8 s | 20 mm | 20 mm | 35 mm | 0 of 20 | 0.209 m/s | 16.1° |
| ISSR 4 | 50 mm | 0.8 s | 10 mm | 30 mm | 35 mm | 0 of 20 | 0.187 m/s | 6.1° |
| ISSR 5 | 30 mm | 0.6 s | 10 mm | 20 mm | 35 mm | 0 of 20 | 0.167 m/s | 3.2° |
| Hiwonder's numbers | 20 mm | 1.5 s | 15 mm | 35 mm | 25 mm | 0 of 20 | 0.026 m/s | 15.6° |
| Policy of 004, commanded 0.25 m/s | | | | | | 0 of 20 | 0.212 m/s | 0.9° |

The tilt of Hiwonder's numbers includes their 15° body lean.

The chosen gait moves faster than its planned 0.15 m/s: the body rocks on its feet, so each foot travels 69 mm along the
body where 39 mm was planned.
With the leg servos limited to their listed 3.43 Nm in place of 4 Nm, the chosen gait reached 0.238 m/s and the policy
0.214 m/s, both with 0 falls in 6 trials.

The speed depends on the servo inertia (armature), so the table gives a range. The trials above use
0.1 kg m². The chosen gait, 5 trials each:

| Servo inertia | Falls | Speed | Time a leg joint spends above 3.43 Nm |
|---|---|---|---|
| 0.1 kg m² | 0 of 5 | 0.254 m/s | 27% |
| 0.05 kg m² | 0 of 5 | 0.209 m/s | 10% |
| 0.02 kg m² | 0 of 5 | 0.159 m/s | 0% |
| 0.01 kg m² | 0 of 5 | 0.139 m/s | 0% |
| 0.004 kg m² | 0 of 5 | 0.126 m/s | 0% |

A gait that falls: step 60 mm, period 0.6 s, lift 20 mm. The body rocks further sideways at each step (2°, 8°, 23°),
lands on the edge of one foot and goes over 2.0 s after the start.

## How to cite

    Indian School of Space and Robotics (ISSR). How fast can it walk? ISSR AiNex, experiment 005, 2026.
    https://github.com/issr-labs/ISSR-AiNex-Hiwonder/tree/main/experiments/005-gait-optimisation
