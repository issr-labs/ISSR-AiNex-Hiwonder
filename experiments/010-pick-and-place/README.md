# 010: Can it pick up a block it sees and put it on a tray?

[![Can it pick up a block it sees and put it on a tray?](../../docs/images/experiments/010.jpg)](film.mp4)

Click the picture for the film.

**Authors:** Indian School of Space and Robotics (ISSR)

**Model:** ISSR AiNex 0.1.0, MuJoCo 3.14.0

[Film](clip.mp4)

## Question

How often does the robot find a 30 mm block with its head camera, grip it by friction and put it on a tray?

## Answer

Yes, 60 of 60 times (95% interval: at least 94%), for a 30 mm block inside a 20 × 30 mm patch in front of it. The camera places the block to within about 3 mm.

## Method

- The robot stands at a 125 mm high table on a fixed stance. On the spot this sways less than the walking policy:
  0.07 mm against 5.3 mm at the hand.
- The head camera finds the block by colour (HSV). Its top face, projected on the known table height, gives position and
  angle. True positions are used for scoring only.
- Inverse kinematics of the four right arm joints, inside the servo reach. Servo torque is limited to 1.18 Nm.
- The gripper closes until its servo lags its goal by 0.10 rad. After the lift the finger is asked up to three times to close
  further; if it moves each time, the hand is empty. Up to three tries at the block.
- Block: 30 mm, 15 to 30 g, friction 0.5 to 1.0, turned up to 15° either way.
- Block centre: x 105 to 125 mm in front of the robot, y -70 to -40 mm (to its right).
- 60 random trials, then 16 at the corners of these ranges with friction 0.5, then 8 with the
  block 10 mm outside each side of the area.

Nothing fixes a block to the hand: it is held by contact and friction only. Hiwonder's hand meshes become solid hulls in
MuJoCo and fill the gap between the fingers, so [`issr_ainex/arms.py`](../../issr_ainex/arms.py) replaces them by boxes
measured from the meshes when the scene loads (finger friction 1.0).

Matching Hiwonder node: `color_sort_node.py`, which plays recorded arm actions. No code of it is used.

## Reproduce

    python experiments/010-pick-and-place/run.py --trials 60 --seed 2
    python experiments/010-pick-and-place/demo.py            # film
    python experiments/010-pick-and-place/demo.py --live     # in the viewer

[`results.json`](results.json) holds the counts, [`trials.csv`](trials.csv) every trial.

## Result

| Trials | On the tray | At the first try | Failures |
|---|---|---|---|
| Random, 60 | 60 | 60 | none |
| Corners, 16 | 16 | 13 | none |
| 10 mm outside, 8 | 8 | 7 | none |

At the inner side of the area (y -40 mm and beyond) the arm cannot turn the hand far enough for a block turned -15°. All
4 first-try misses are there; the second try worked each time. Positions more than 10 mm outside were not tested.

- Camera position error: median 2.6 mm, worst 3.2 mm.
- Highest arm servo load: 26 % of the limit.
- Tuning used seed 1 and the corner cases. The random trials use seed 2. An earlier version of the holding check was also run on
  seed 2, with 60 of 60 random and 15 of 16 corner trials on the tray; the check was then changed because of the failed corner trial.

## How to cite

    Indian School of Space and Robotics (ISSR). Can it pick up a block it sees and put it on a tray? ISSR AiNex, experiment 010, 2026.
    https://github.com/issr-labs/ISSR-AiNex-Hiwonder/tree/main/experiments/010-pick-and-place
