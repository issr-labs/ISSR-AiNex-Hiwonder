# ISSR AiNex

MuJoCo model of the Hiwonder AiNex humanoid.

| File | Contents |
|---|---|
| `ainex.xml` | The robot: bodies, joints, servos, sensors, head camera, standing pose |
| `scene.xml` | The robot on a flat floor |
| `meshes/` | Hiwonder's meshes |

`ainex.xml` is generated. Rebuild it with `python tools/build_ainex.py <checkout of Hiwonder/ainex>`.

## Parameters

| Parameter | Value | Source |
|---|---|---|
| Kinematics, joint axes, link masses and inertia | 24 joints, 2.347 kg | Hiwonder `ainex_description` |
| Joint range | ±2.09 rad | Hiwonder `ainex_description` |
| Leg servo torque limit | 3.43 Nm (35 kg·cm) | Hiwonder product page; assignment to the leg joints by ISSR |
| Arm, head and gripper torque limit | 1.18 Nm (12 kg·cm) | Distributor rating of the HX-12H servo named on the product page; assignment by ISSR |
| Servo position gain | legs 30, others 8, damping ratio 1 | Set by ISSR |
| Joint damping, armature, friction loss | 0.05, 0.004, 0.02 | Set by ISSR |
| Floor friction | 1.0 | Set by ISSR |
| Foot contact | flat box under each sole | ISSR, sized from the foot mesh |
| Head camera | 640 × 480, on the tilting head | Field of view from Hiwonder's Gazebo file |
| IMU | gyro, accelerometer, orientation | Position and frame from Hiwonder `ainex_description` |

Hiwonder lists the Standard kit at 2.45 kg.

## Checks

`python tests/check_model.py`, MuJoCo 3.14.0.

| Test | Result |
|---|---|
| Each joint commanded on its own, no gravity | largest error 1.2 mrad |
| Standing for 10 s | worst tilt 0.44°, peak servo load 6% of the limit |

Push recovery is measured in [experiment 001](../experiments/001-standing-push/).

## Contact and next steps

Contact is computed between the robot and the floor. Self-collision and servo values measured on a
physical AiNex are planned.

**Walking uses other leg settings.** `issr_ainex.SimRobot` sets the legs to what the walking policy was trained with: torque limit
4 Nm, gain 30, damping 1, armature 0.1 kg·m². Load `ainex.xml` alone with a walking policy and expect falls: at armature 0.004
12 of 14 walks fell ([experiment 003](../experiments/003-sim-to-robot/)).
