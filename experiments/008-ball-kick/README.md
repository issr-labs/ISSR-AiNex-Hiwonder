# 008: Can it find a ball and kick it?

[![Can it find a ball and kick it?](../../docs/images/experiments/008.jpg)](clip.mp4)

Click the picture for the film.

**Authors:** Indian School of Space and Robotics (ISSR)

**Model:** ISSR AiNex 0.1.0, MuJoCo 3.14.0, walking policy from AiNexGym

## Question

How often does the robot find a ball, walk to it and kick it, using only its head camera?

## Answer

Yes, in 20 of 20 trials, using only the camera in its head (95% interval: at least 83%). With a wide angle lens at the same picture size the far ball shrinks to 2 or 3 points and gets lost.

## Method

1. Search: turn on the spot and look far and near in turn until the ball is seen twice in a row.
2. Walk: the head follows the ball. The ball's place on the floor comes from its direction in the
   picture, the head servo angles and the IMU. The robot steers so that the ball ends up in front of
   the nearer foot.
3. Line up: stop with the ball 155 mm ahead. If it is more than 22 mm to the side of the foot, step
   back and try again.
4. Kick: shift the weight over one leg, swing the other for 0.2 s, and stand again.

The ball is 50 mm wide and weighs 15 g. It starts 0.4 to 1.5 m away in any direction. A run ends
after the kick or after 90 s. A kick counts if the ball rolls at least 0.3 m, within 45° of straight
ahead. The floor has grey squares and the ISSR wordmark every 2 m; the robot sees both. The walking policy moves the legs in steps 1 to 3; the kick is a sequence of poses.

The same task on the robot: Hiwonder's `kick_ball` node (`ainex_example`, MIT), which searches with five
head positions while turning, then plays the stored action `left_shot` or `right_shot`.

## Reproduce

    python experiments/008-ball-kick/run.py
    python experiments/008-ball-kick/record.py <folder>            # the runs in the arena
    python experiments/008-ball-kick/film.py <folder> film.mp4     # the film
    python experiments/008-ball-kick/demo.py
    python experiments/008-ball-kick/demo.py --wide
    python experiments/008-ball-kick/demo.py --live

The trial number sets the random seed (100 + number).

## Result

| Camera | Ball seen | Reached | Kicked | Falls | Mean ball travel | Mean time |
|---|---|---|---|---|---|---|
| 62° view, 160 × 120, 20 trials | 20 of 20 | 20 of 20 | 20 of 20 | 0 of 20 | 1.05 m | 21 s |
| 62° view, 160 × 120, trials 0 to 4 | 5 of 5 | 5 of 5 | 5 of 5 | 0 of 5 | 0.87 m | 21 s |
| 120° view, 160 × 120, trials 0 to 4 | 5 of 5 | 2 of 5 | 2 of 5 | 0 of 5 | 0.77 m | 18 s |
| 120° view, 320 × 240, trials 0 to 4 | 5 of 5 | 5 of 5 | 5 of 5 | 0 of 5 | 0.78 m | 18 s |
| ISSR arena, dark floor, 62° view, 160 × 120, 20 trials | 20 of 20 | 20 of 20 | 20 of 20 | 0 of 20 | 0.84 m | 20 s |
| ISSR arena, dark floor, 120° view, 160 × 120, 5 trials | 5 of 5 | 4 of 5 | 4 of 5 | 0 of 5 | 0.78 m | 37 s |

Ball travel is measured 2 s after the kicking motion ends. With the 62° view it was 0.76 to 2.59 m, within 8° of straight ahead.

The film shows the runs in the ISSR arena ([`results-arena.json`](results-arena.json)); the other rows were run on a pale
floor. With the wide view 4 of 5 succeeded in the arena and 2 of 5 on the pale floor. The failed runs have one cause: in a 120° view at 160 × 120 a ball 1.3 to 1.4 m away is 2 to 3 pixels
wide, at the edge of what the detector accepts. It was seen in about 9% of the pictures and lost 41 to 44 times in
90 s ([`clip-wide.mp4`](clip-wide.mp4)). At 320 × 240 the same trials succeed.

## How to cite

    Indian School of Space and Robotics (ISSR). Can it find a ball and kick it? ISSR AiNex, experiment 008, 2026.
    https://github.com/issr-labs/ISSR-AiNex-Hiwonder/tree/main/experiments/008-ball-kick
