# 001: Standing push test

**Authors:** Indian School of Space and Robotics (ISSR)

**Model:** ISSR AiNex 0.1.0, MuJoCo 3.14.0

![9.0 N and 9.5 N from the front](push.gif)

## Question

How large a short push does the robot survive while its servos hold the standing pose,
with no balance feedback?

## Method

The robot stands for 1 s. A horizontal force then acts on the body for 0.1 s, and the run
continues to 4 s. The robot has fallen if the body tilts more than 45°. The force rises in
0.5 N steps until the robot falls.

## Reproduce

    python experiments/001-standing-push/run.py
    python experiments/001-standing-push/video.py

The first command writes [`results.json`](results.json), the second the video. The simulation has no random input.

## Result

| Push from | Survives | Falls at |
|---|---|---|
| Front | 9.0 N | 9.5 N |
| Back | 12.0 N | 12.5 N |
| Left | 13.5 N | 14.0 N |
| Right | 13.5 N | 14.0 N |

This is the baseline for balance controllers on this model.

## How to cite

    Indian School of Space and Robotics (ISSR). Standing push test. ISSR AiNex, experiment 001, 2026.
    https://github.com/issr-labs/ISSR-AiNex-Hiwonder/tree/main/experiments/001-standing-push
