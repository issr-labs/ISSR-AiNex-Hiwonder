# 002: Is the simulated robot the same as Hiwonder's robot description?

[![Is the simulated robot the same as Hiwonder's robot description?](../../docs/images/experiments/002.jpg)](clip.mp4)

Click the picture for the film.

**Authors:** ISSR

**Model:** ISSR AiNex 0.1.0, MuJoCo 3.14.0

Film: [clip.mp4](clip.mp4), 12 s. Hiwonder URDF, ISSR model, and both overlaid.

## Question

Does `model/ainex.xml` reproduce Hiwonder's URDF of the AiNex?

## Answer

Yes. In 2,000 random poses no link is more than 0.2 nanometres away from where Hiwonder's file puts it, and all masses are equal. Two knees and two shoulders cannot use the full range the file promises: the servo stops first.

## Method

- Reference: MuJoCo's own URDF import of `ainex.urdf`. It shares no parsing code with `tools/build_ainex.py`.
- `ainex.urdf` is Hiwonder's `ainex.urdf.xacro` (commit `3a5149a`), expanded with the ROS xacro tool 2.2.0.
- Each link: mass, centre of mass, inertia. Each joint: parent, axis, origin, frame, limits.
- Whole robot: 2,000 random poses of the body and all 24 joints within the URDF limits, joint speeds up to 5 rad/s.
  Compared: link positions and rotations, mass matrix, gravity torques, velocity torques.
- Servo inertia (armature) is not in the URDF and is set to zero in both models for this comparison.

## Reproduce

    python experiments/002-urdf-to-mujoco/run.py       # random seed 1, 15 s
    python experiments/002-urdf-to-mujoco/film.py      # clip.mp4, 1 min
    python -m pytest tests/test_urdf_match.py

`run.py --source <checkout of Hiwonder/ainex>` also compares the mesh files.
`run.py --also <file>` compares a second URDF.

## Result

| Quantity | Compared | Largest error |
|---|---|---|
| Link mass | 25 links | 0 |
| Total mass | 2.3475 kg | 0 |
| Centre of mass | 25 links | 6.4e-11 m |
| Inertia | 25 links | 3.9e-15 kg·m² |
| Joint parent | 24 joints | 24 of 24 equal |
| Joint axis, frame, limits | 24 joints | 0 |
| Joint origin | 24 joints | 6.3e-11 m |
| Link position | 2,000 poses | 1.7e-10 m |
| Link rotation | 2,000 poses | 0 |
| Mass matrix | 2,000 poses | 3.7e-11 relative |
| Gravity torque | 2,000 poses | 2.8e-10 Nm (largest torque 0.51 Nm) |
| Velocity torque | 2,000 poses | 6.5e-10 Nm |
| IMU position, rotation | zero pose | 1.2e-11 m, 5e-16 rad |
| Camera position, direction | zero pose | 7.4e-11 m, 0 |
| Mesh files | 25 | 25 identical |

AiNexGym's `ainex_v2.urdf` gives the same errors for links, joints, poses and torques. Its joint limits are its own.

`tests/test_urdf_match.py` changes one knee link at a time and the comparison reports each change: mass by 1 g,
axis reversed, origin by 0.1 mm, inertia by 5%.

### Left and right side of the URDF

The two sides have equal masses. Largest differences from a mirror image: centre of mass 0.005 mm, joint origin
0.005 mm, inertia 0.04%. Over 500 mirrored poses the largest position error is 0.007 mm.

| Joint | Right angle for a mirrored pose |
|---|---|
| Shoulder pitch, elbow pitch | the same as left |
| All other pairs | minus left |

### Joint range the robot can use

A servo turns 240 degrees around its zero position. All values are model angles in rad.

| Joint | URDF | Servo | Usable |
|---|---|---|---|
| Left knee | -2.09 to 2.09 | -1.005 to 3.183 | -1.005 to 2.09 |
| Right knee | -2.09 to 2.09 | -3.183 to 1.005 | -2.09 to 1.005 |
| Left shoulder pitch | -2.09 to 2.09 | -0.524 to 3.665 | -0.524 to 2.09 |
| Right shoulder pitch | -2.09 to 2.09 | -0.524 to 3.665 | -0.524 to 2.09 |
| Other 20 joints | -2.09 to 2.09 | -2.094 to 2.094 | -2.09 to 2.09 |

These are servo limits. Contact between robot parts limits some joints further.
Servo zero positions and directions: `issr_ainex/servos.py`. All 24 rows: `results.json`.

## How to cite

    Indian School of Space and Robotics (ISSR). Is the simulated robot the same as Hiwonder's robot description? ISSR AiNex, experiment 002, 2026.
    https://github.com/issr-labs/ISSR-AiNex-Hiwonder/tree/main/experiments/002-urdf-to-mujoco
