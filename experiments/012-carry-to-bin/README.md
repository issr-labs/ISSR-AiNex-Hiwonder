# 012: Can it carry a block while walking and drop it in a bin?

[![Can it carry a block while walking and drop it in a bin?](../../docs/images/experiments/012.jpg)](film.mp4)

Click the picture for the film.

**Authors:** Indian School of Space and Robotics (ISSR)

**Model:** ISSR AiNex 0.1.0, MuJoCo 3.14.0

[Film](clip.mp4)

## Question

How often does the robot carry a block while walking to a bin it finds with its camera, and drop it in?

## Answer

Yes, 36 of 36 times (95% interval: at least 90%). It finds the bin with its camera and takes about 25 s.

## Method

- The robot picks a red block (30 mm, 20 g, friction 0.8) from the table as in [experiment 010](../010-pick-and-place).
- It steps back for 2.5 s with heading hold, then turns on the spot until the head camera sees the yellow bin.
- It walks to the bin, steered by the camera, with the walking policy of [`issr_ainex/policy.py`](../../issr_ainex/policy.py).
  At the bin it stands on a fixed stance, reaches over the rim and opens the hand.
- The bin is 90 mm wide and 90 mm high. It starts 0.45 to 0.80 m from the robot, 80° to 150° to its left or right, turned up
  to 45°. The robot is told on which side to look first.
- True positions are used for scoring only.

Nothing fixes a block to the hand: it is held by contact and friction only. Hiwonder's hand meshes become solid hulls in
MuJoCo and fill the gap between the fingers, so [`issr_ainex/arms.py`](../../issr_ainex/arms.py) replaces them by boxes
measured from the meshes when the scene loads (finger friction 1.0).

Matching Hiwonder node: `autonomous_transport_node.py`, which walks to a block, lifts it with a recorded action and puts it down
at an AprilTag. No code of it is used.

## Reproduce

    python experiments/012-carry-to-bin/run.py --trials 36 --seed 2
    python experiments/012-carry-to-bin/demo.py            # film
    python experiments/012-carry-to-bin/demo.py --live     # in the viewer

## Result

| Bin starts on the | In the bin | Time |
|---|---|---|
| Left | 18 of 18 | 22 to 28 s |
| Right | 18 of 18 | 21 to 30 s |

- In the bin: 36 of 36.
- Median time of the good trials: 25 s of simulated time.
- Failures: none.

## How to cite

    Indian School of Space and Robotics (ISSR). Can it carry a block while walking and drop it in a bin? ISSR AiNex, experiment 012, 2026.
    https://github.com/issr-labs/ISSR-AiNex-Hiwonder/tree/main/experiments/012-carry-to-bin
