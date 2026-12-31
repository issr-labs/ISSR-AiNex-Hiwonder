# 004: Does it walk where it is told?

[![Does it walk where it is told?](../../docs/images/experiments/004.jpg)](film.mp4)

Click the picture for the film.

**Authors:** Indian School of Space and Robotics (ISSR)

**Model:** ISSR AiNex, MuJoCo 3.14.0. Walking policy: AiNexGym `ainex_walk_v2` by
[JerryPlain/AiNexGym](https://github.com/JerryPlain/AiNexGym), Apache-2.0, trained in Genesis and unchanged
(`third_party/ainexgym/`). ISSR did not train this policy.

Film: [`clip.mp4`](clip.mp4)

## Question

How well does the policy follow walking commands on ISSR's model, and how large a push does it survive?

## Answer

Forwards yes, sideways hardly. It reaches 81 to 86% of the forward speed it is told, but only 22 to 30% sideways. No falls in 108 walks (95% interval: at most 3.4% fall).

## Method

Walking: 9 commands, 12 trials of 10 s each. Each trial has its own floor friction (0.4 to 1.2), start direction and
start angles (up to 0.05 rad off, all leg joints). Speeds are averaged over the last 8 s. Straight walks steer to hold
their heading. Leg servos: gain 30, damping 1, torque limit 4 Nm, armature 0.1 kg m², as in the policy's training.

Push: a horizontal force on the body for 0.1 s, standing or walking at 0.15 m/s, at four moments of the 1 s gait cycle.
The force starts at 3 N and rises by 1 N until the robot falls at one of the four moments. Floor friction 1.0.
A fall is a tilt above 45° or a body height below 0.13 m.

## Reproduce

    python experiments/004-walking/run.py walk      # trials-walk.csv, seed 4
    python experiments/004-walking/run.py push      # trials-push.csv, no random input
    python experiments/004-walking/run.py report    # results.json
    python experiments/004-walking/demo.py          # clip.mp4, or --live for the viewer

## Result

No falls in 108 walking trials.

| Command | Commanded | Measured | Share |
|---|---|---|---|
| Forward | 0.10 m/s | 0.081 m/s | 81% |
| Forward | 0.15 m/s | 0.128 m/s | 86% |
| Forward | 0.25 m/s | 0.213 m/s | 85% |
| Back | 0.10 m/s | 0.062 m/s | 62% |
| Left | 0.05 m/s | 0.015 m/s | 30% |
| Right | 0.05 m/s | 0.011 m/s | 22% |
| Turn left | 0.50 rad/s | 0.299 rad/s | 60% |
| Turn right | 0.50 rad/s | 0.309 rad/s | 62% |

Mean heading error on straight walks: 0.4° to 3.7°, largest at 0.25 m/s. Standing for 10 s without steering: 2.5°.

Largest push survived at all four moments, and the force of the first fall:

| Push from | Servos only, standing ([001](../001-standing-push/)) | Policy, standing | Policy, walking |
|---|---|---|---|
| Front | 9.0 N, falls at 9.5 N | 9 N, falls at 10 N | 8 N, falls at 9 N |
| Back | 12.0 N, falls at 12.5 N | 12 N, falls at 13 N | 11 N, falls at 12 N |
| Left | 13.5 N, falls at 14.0 N | 14 N, falls at 15 N | 10 N, falls at 11 N |
| Right | 13.5 N, falls at 14.0 N | 13 N, falls at 14 N | 7 N, falls at 8 N |

The fall at 11 N from the left happens when only the right foot is down: the body rolls 16° onto the outer edge of that
foot, the gait clock keeps running, the left foot lands off balance and the robot goes over backwards 1.0 s after the push.

Experiment 001 uses the model's own armature, 0.004 kg m².

## How to cite

    Indian School of Space and Robotics (ISSR). Does it walk where it is told? ISSR AiNex, experiment 004, 2026.
    https://github.com/issr-labs/ISSR-AiNex-Hiwonder/tree/main/experiments/004-walking

Cite AiNexGym for the policy.
