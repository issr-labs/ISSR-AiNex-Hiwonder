<p align="center"><img src="assets/issr-lockup.png" alt="Indian School of Space and Robotics" width="420"></p>

<h1 align="center">ISSR AiNex</h1>

<p align="center">Experiments on the Hiwonder AiNex humanoid</p>

<p align="center">
<img src="https://img.shields.io/badge/code-Apache--2.0-blue" alt="Code: Apache-2.0">
<img src="https://img.shields.io/badge/models%20and%20data-CC%20BY%204.0-lightgrey" alt="Models and data: CC BY 4.0">
<img src="https://img.shields.io/badge/MuJoCo-3.14.0-black" alt="MuJoCo 3.14.0">
</p>

![A 9.0 N push and a 9.5 N push on the model, side by side](experiments/001-standing-push/push.gif)

The Indian School of Space and Robotics (ISSR) is an advanced physical AI and humanoid research
organisation. This repository holds ISSR's model of the AiNex, its experiments and their results.
Each experiment has a number, runs with one command and can be cited on its own.

## Experiments

<!-- experiments: made by tools/make_index.py -->

### Movement

<table>
<tr>
<td width="50%" valign="top"><a href="experiments/004-walking/"><img src="docs/images/experiments/004.jpg" width="400" alt="Does it walk where it is told?"><br><b>Does it walk where it is told?</b></a><br>Forwards yes, sideways hardly.</td>
<td width="50%" valign="top"><a href="experiments/005-gait-optimisation/"><img src="docs/images/experiments/005.jpg" width="400" alt="How fast can it walk?"><br><b>How fast can it walk?</b></a><br>0.13 to 0.25 m/s, depending on the inertia of the servo gears.</td>
</tr>
<tr>
<td width="50%" valign="top"><a href="experiments/006-actions-and-steps/"><img src="docs/images/experiments/006.jpg" width="400" alt="Can it dance, climb a step and cross a hurdle?"><br><b>Can it dance, climb a step and cross a hurdle?</b></a><br>It waves, bows, squats and dances without a fall in 40 tries.</td>
<td width="50%" valign="top"><a href="experiments/013-jump/"><img src="docs/images/experiments/013.jpg" width="400" alt="How high can it jump?"><br><b>How high can it jump?</b></a><br>About 31 mm, landing on both feet in 100 of 100 trials.</td>
</tr>
<tr>
<td width="50%" valign="top"><a href="experiments/014-backflip/"><img src="docs/images/experiments/014.jpg" width="400" alt="What would it need to do a backflip?"><br><b>What would it need to do a backflip?</b></a><br>Much stronger leg servos.</td>
<td width="50%" valign="top"><a href="experiments/015-dead-motor/"><img src="docs/images/experiments/015.jpg" width="400" alt="One leg motor dies while walking. Does it fall?"><br><b>One leg motor dies while walking. Does it fall?</b></a><br>Mostly yes, if the motor goes limp: 89 falls in 120 trials.</td>
</tr>
<tr>
<td width="50%" valign="top"><a href="experiments/016-rough-ground/"><img src="docs/images/experiments/016.jpg" width="400" alt="How rough can the ground be?"><br><b>How rough can the ground be?</b></a><br>Tiles up to 6 mm high and slopes of 4° in any direction: no falls in 20 walks each.</td>
<td width="50%" valign="top"><a href="experiments/001-standing-push/"><img src="docs/images/experiments/001.jpg" width="400" alt="How hard a push can it take standing still?"><br><b>How hard a push can it take standing still?</b></a><br>A 0.1 s push of 9 N from the front, 12 N from behind or 13.5 N from the side.</td>
</tr>
</table>

### Seeing

<table>
<tr>
<td width="50%" valign="top"><a href="experiments/007-colour-tracking/"><img src="docs/images/experiments/007.jpg" width="400" alt="How fast can a ball move before it loses sight of it?"><br><b>How fast can a ball move before it loses sight of it?</b></a><br>With the head alone it still follows a ball at 320° a second, though 23° behind.</td>
<td width="50%" valign="top"><a href="experiments/008-ball-kick/"><img src="docs/images/experiments/008.jpg" width="400" alt="Can it find a ball and kick it?"><br><b>Can it find a ball and kick it?</b></a><br>Yes, in 20 of 20 trials, using only the camera in its head (95% interval: at least 83%).</td>
</tr>
<tr>
<td width="50%" valign="top"><a href="experiments/009-line-following/"><img src="docs/images/experiments/009.jpg" width="400" alt="Can it follow a line on the floor?"><br><b>Can it follow a line on the floor?</b></a><br>Straight lines, bends and a 90° corner, within about 2 cm on average.</td>
</tr>
</table>

### Hands

<table>
<tr>
<td width="50%" valign="top"><a href="experiments/010-pick-and-place/"><img src="docs/images/experiments/010.jpg" width="400" alt="Can it pick up a block it sees and put it on a tray?"><br><b>Can it pick up a block it sees and put it on a tray?</b></a><br>Yes, 60 of 60 times (95% interval: at least 94%), for a 30 mm block inside a 20 × 30 mm patch in front of it.</td>
<td width="50%" valign="top"><a href="experiments/011-colour-sorting/"><img src="docs/images/experiments/011.jpg" width="400" alt="Can it sort blocks by colour?"><br><b>Can it sort blocks by colour?</b></a><br>Yes. 30 of 30 blocks went to the tray of their colour (95% interval: at least 88%).</td>
</tr>
<tr>
<td width="50%" valign="top"><a href="experiments/012-carry-to-bin/"><img src="docs/images/experiments/012.jpg" width="400" alt="Can it carry a block while walking and drop it in a bin?"><br><b>Can it carry a block while walking and drop it in a bin?</b></a><br>Yes, 36 of 36 times (95% interval: at least 90%).</td>
</tr>
</table>

### Build and program your own

<table>
<tr>
<td width="50%" valign="top"><a href="experiments/017-servo-load/"><b>Which servo does a robot this size need?</b></a><br>For slow squats 1.1 Nm is enough.</td>
<td width="50%" valign="top"><a href="experiments/003-sim-to-robot/"><img src="docs/images/experiments/003.jpg" width="400" alt="What must be right for a walk to carry over to the robot?"><br><b>What must be right for a walk to carry over to the robot?</b></a><br>The inertia of the servo gears.</td>
</tr>
<tr>
<td width="50%" valign="top"><a href="experiments/002-urdf-to-mujoco/"><img src="docs/images/experiments/002.jpg" width="400" alt="Is the simulated robot the same as Hiwonder's robot description?"><br><b>Is the simulated robot the same as Hiwonder's robot description?</b></a><br>Yes. In 2,000 random poses no link is more than 0.2 nanometres away from where Hiwonder's file puts it, and all masses are equal.</td>
</tr>
</table>

<!-- end of experiments -->


## Model

![The ISSR AiNex model from the front, at an angle and from the side](docs/images/ainex-stand.png)

| Property | Value |
|---|---|
| Robot | Hiwonder AiNex |
| Joints | 24 |
| Mass | 2.347 kg |
| Sensors | gyro, accelerometer, orientation, 24 joint positions, head camera 640 × 480 |
| Simulator | MuJoCo 3.14.0 |

Parameters and their sources: [`model/`](model/).

## Quick start

    pip install -r requirements.txt
    python tests/check_model.py
    python experiments/001-standing-push/run.py
    python tools/demos.py            # menu of live simulations and films
    python -m mujoco.viewer --mjcf=model/scene.xml

In Python, from the repository folder:

```python
import mujoco
import issr_ainex

model, data = issr_ainex.load()
mujoco.mj_step(model, data)
```

## Layout

| Folder | Contents |
|---|---|
| `model/` | The robot model and its parameters |
| `experiments/` | One numbered folder per experiment |
| `issr_ainex/` | Code the experiments share |
| `tools/` | Builds the model, calibrates the servos, menu of live simulations, makes the films and this list |
| `tests/` | Checks the model, the URDF conversion and the robot interface |
| `docs/` | URDF conversion, simulation to robot |
| `third_party/` | Walking policy weights with their licence |

## Planned

- Self-collision
- Servo gains, friction and gear inertia measured on a physical AiNex

## Cite

```bibtex
@software{issr_ainex_2026,
  author  = {{Indian School of Space and Robotics}},
  title   = {ISSR AiNex: experiments on the Hiwonder AiNex humanoid},
  year    = {2026},
  version = {0.2.0},
  url     = {https://github.com/issr-labs/ISSR-AiNex-Hiwonder}
}
```

## Contribute

Experiments, trained policies and fixes are welcome by pull request, with the author named.
See [CONTRIBUTING.md](CONTRIBUTING.md).

## Licence

- Code: [Apache-2.0](LICENSE)
- ISSR's models, documentation, images and data: [CC BY 4.0](LICENSE-MODELS)
- Hiwonder's meshes and robot description: Hiwonder's own licence, see [NOTICE](NOTICE)

## Contact

[issr.co.in](https://issr.co.in) · info@issr.co.in
