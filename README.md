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

| No. | Experiment | Result |
|---|---|---|
| [001](experiments/001-standing-push/) | Standing push test | Survives 9.0 to 13.5 N for 0.1 s |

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
| `tools/` | Builds the model from Hiwonder's description |
| `tests/` | Checks the model |

## Planned

- A walking policy
- Self-collision
- Servo gains and friction measured on a physical AiNex

## Cite

```bibtex
@software{issr_ainex_2026,
  author  = {{Indian School of Space and Robotics}},
  title   = {ISSR AiNex: experiments on the Hiwonder AiNex humanoid},
  year    = {2026},
  version = {0.1.0},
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
