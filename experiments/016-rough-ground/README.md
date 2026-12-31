# 016: How rough can the ground be?

[![How rough can the ground be?](../../docs/images/experiments/016.jpg)](clip.mp4)

Click the picture for the film.

**Authors:** Indian School of Space and Robotics (ISSR)

**Model:** ISSR AiNex 0.1.0, MuJoCo 3.14.0, walking policy from AiNexGym

## Question

On which slopes, slippery floors and uneven tiles does the robot keep walking?

## Answer

Tiles up to 6 mm high and slopes of 4° in any direction: no falls in 20 walks each. At 8° it still goes down and across, but falls going up (19 of 20); at 12° it always falls. With 12 mm tiles 8 of 20 fell. A slippery floor does not bring it down at this slow speed, even at a grip of 0.05.

## Method

The robot walks 8 s at a commanded 0.15 m/s with the policy of [experiment 004](../004-walking/), which feels its own tilt and joints and does not
see the ground. Every ground: 20 walks with random start pose; floor friction 0.6 to 1.0, except on the slippery floors. Slopes are made by leaning
gravity, which is the same as tilting the floor. Uneven floor: fixed 60 mm tiles, each of a random height from 0 to the number given, after a
flat first step.

Fall: tilt above 45° or body below 0.13 m.

## Reproduce

    python experiments/016-rough-ground/run.py
    python experiments/016-rough-ground/film.py film.mp4

## Result

| Ground | Falls | Forward speed of the walks without a fall |
|---|---|---|
| Flat | 0 of 20 | 0.13 m/s |
| 4° uphill | 0 of 20 | 0.06 m/s |
| 8° uphill | 19 of 20 | -0.05 m/s |
| 12° uphill | 20 of 20 | – |
| 4° downhill | 0 of 20 | 0.18 m/s |
| 8° downhill | 0 of 20 | 0.23 m/s |
| 12° downhill | 20 of 20 | – |
| 4° across the slope | 0 of 20 | 0.10 m/s |
| 8° across the slope | 0 of 20 | 0.06 m/s |
| 12° across the slope | 20 of 20 | – |
| Grip 0.20 | 0 of 20 | 0.12 m/s |
| Grip 0.10 | 0 of 20 | 0.12 m/s |
| Grip 0.05 | 0 of 20 | 0.12 m/s |
| Tiles up to 3 mm | 0 of 20 | 0.12 m/s |
| Tiles up to 6 mm | 0 of 20 | 0.10 m/s |
| Tiles up to 9 mm | 3 of 20 | 0.07 m/s |
| Tiles up to 12 mm | 8 of 20 | 0.02 m/s |

With 0 falls in 20 the true rate can still be up to 17% (95% interval). Speed is the way made forward in 8 s, start included.
The one walk that did not fall going up 8° slid backwards. On the slippery floors the feet do slide: the sideways force reaches the grip limit all the time.

## Conditions

MuJoCo simulation, 0.15 m/s, straight ahead, one policy. The tiles are fixed to the floor.

## How to cite

    Indian School of Space and Robotics (ISSR). How rough can the ground be? ISSR AiNex, experiment 016, 2026.
    https://github.com/issr-labs/ISSR-AiNex-Hiwonder/tree/main/experiments/016-rough-ground
