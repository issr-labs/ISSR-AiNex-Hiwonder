# 011: Can it sort blocks by colour?

[![Can it sort blocks by colour?](../../docs/images/experiments/011.jpg)](film.mp4)

Click the picture for the film.

**Authors:** Indian School of Space and Robotics (ISSR)

**Model:** ISSR AiNex 0.1.0, MuJoCo 3.14.0

[Film](clip.mp4)

## Question

How often does the robot name the colour of a block and put it on the tray of that colour?

## Answer

Yes. 30 of 30 blocks went to the tray of their colour (95% interval: at least 88%).

## Method

- Red, green and blue blocks (30 mm, 20 g, friction 0.8) arrive one at a time in random order, in a 20 x 20 mm area, turned
  up to 15° either way.
- The head camera names the colour and gives the position. The right hand puts the block on the tray of that colour. The tray
  positions are given.
- Camera, arm and grip as in [experiment 010](../010-pick-and-place). Up to three tries for each block.
- Blocks are scored by true position after all three have been moved, so a block knocked off its tray later counts as a failure.

Nothing fixes a block to the hand: it is held by contact and friction only. Hiwonder's hand meshes become solid hulls in
MuJoCo and fill the gap between the fingers, so [`issr_ainex/arms.py`](../../issr_ainex/arms.py) replaces them by boxes
measured from the meshes when the scene loads (finger friction 1.0).

Matching Hiwonder node: `color_sort_node.py`, which plays a recorded right hand action for red, a left hand action for blue and
shakes the head for green. No code of it is used.

## Reproduce

    python experiments/011-colour-sorting/run.py --rounds 10 --seed 2
    python experiments/011-colour-sorting/demo.py            # film
    python experiments/011-colour-sorting/demo.py --live     # in the viewer

## Result

| | Red | Green | Blue | All |
|---|---|---|---|---|
| On the right tray | 10 of 10 | 10 of 10 | 10 of 10 | 30 of 30 |

- Colour named correctly: 30 of 30.
- On the right tray at the first try: 30 of 30.
- Rounds with all three right: 10 of 10.
- Failures: none.

## How to cite

    Indian School of Space and Robotics (ISSR). Can it sort blocks by colour? ISSR AiNex, experiment 011, 2026.
    https://github.com/issr-labs/ISSR-AiNex-Hiwonder/tree/main/experiments/011-colour-sorting
