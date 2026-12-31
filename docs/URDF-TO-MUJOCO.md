# From a URDF to a checked MuJoCo model

The steps used for the AiNex. They work for any URDF. Result for the AiNex:
[experiment 002](../experiments/002-urdf-to-mujoco/).

## 1. Expand the xacro

Many robots ship xacro files. The ROS xacro tool runs without ROS:

    pip install xacro pyyaml
    python -c "import xacro; print(xacro.process_file('robot.urdf.xacro').toxml())" > robot.urdf

Replace `$(find package)/` in a copy of the files with the real folder first. Record the source commit.

## 2. Import the URDF with MuJoCo

This is the reference. Put these settings before `</robot>`:

```xml
<mujoco>
  <compiler meshdir="meshes" strippath="true" balanceinertia="false"
            fusestatic="false" discardvisual="false"/>
</mujoco>
```

| Setting | Why |
|---|---|
| `balanceinertia="false"` | keeps the inertia as written |
| `fusestatic="false"` | keeps links on fixed joints, such as the camera and IMU |
| `discardvisual="false"` | keeps the visual meshes |

A URDF has no free joint. Add one, or the robot is fixed to the world:

```python
spec = mujoco.MjSpec.from_string(text)
spec.body('base_link').add_freejoint()
model = spec.compile()
```

## 3. Build the model

`python tools/build_ainex.py <checkout of Hiwonder/ainex>` writes `model/ainex.xml`.
Links, joints, limits and inertia come from the URDF. The rest has to be added.

| Added or changed | Value | Source |
|---|---|---|
| Leg servo torque | 3.43 Nm | 35 kg·cm on Hiwonder's product page. The URDF has 6 Nm for every joint |
| Arm, head, gripper torque | 1.18 Nm | 12 kg·cm distributor rating of the HX-12H. The URDF has 6 Nm |
| Servo position gain | 30 legs, 8 others, damping ratio 1 | set by ISSR |
| Servo inertia (armature) | 0.004 kg·m² | set by ISSR |
| Joint damping | 0.05 | set by ISSR. The URDF has 0.02 legs and head, 0 arms |
| Joint friction | 0.02 Nm | set by ISSR. The URDF has 0 legs and head, 0.2 arms |
| Floor friction | 1.0 | set by ISSR. Hiwonder's Gazebo file has 1.5 on the feet, 0.2 on the other links |
| Foot contact | box under each sole | sized from the foot mesh. The URDF uses the whole mesh |
| Contact pairs | robot against floor and objects | set by ISSR |
| Camera mount | tilting head | the URDF fixes it to the body; same position at zero angles |
| Camera image | 640 × 480, 62.2° horizontal, 48.7° vertical | Hiwonder's Gazebo file |
| IMU sensors | gyro, accelerometer, orientation | position and frame from the URDF |

For walking, `issr_ainex/robot.py` sets the leg inertia to 0.1 kg·m², the damping gain to 1 and the leg torque limit to 4 Nm,
the values the walking policy was trained with.

## 4. Compare

1. Links: mass, centre of mass, inertia. Rotate the inertia into the link frame first; MuJoCo stores principal axes.
2. Joints: parent, axis, origin, frame, limits.
3. Whole robot in random poses: link positions and rotations, mass matrix, gravity torques, velocity torques.
   Match joints by name; the two models may order them differently. Set the armature to zero in both.
4. Change the model on purpose and confirm that the comparison reports it.

For another robot, change the two model paths and the root link name in `experiments/002-urdf-to-mujoco/run.py`.

## 5. Check the joints against the servos

URDF limits describe the drawing. The servo's zero position and travel decide what the robot can reach.
Four AiNex joints reach less than the URDF states: both knees and both shoulder pitches
([table](../experiments/002-urdf-to-mujoco/#joint-range-the-robot-can-use)).
Directions can differ as well. Four AiNex joints run opposite to the URDF; see [SIM-TO-ROBOT.md](SIM-TO-ROBOT.md).

## 6. Camera field of view

| Source | Says |
|---|---|
| Hiwonder's Gazebo file | 1.085595 rad (62.2°) horizontal at 640 × 480 |
| [Hiwonder's product page](https://www.hiwonder.com/products/ainex) | "120° HD wide-angle camera"; the page does not say horizontal or diagonal |
| Hiwonder's camera launch file | 640 × 480; calibration stored on the robot in `~/.ros/camera_info/head_camera.yaml`, set at the factory |

| 120° measured | Horizontal | Vertical |
|---|---|---|
| horizontally | 120° | 104.8° |
| diagonally | 108.4° | 92.2° |

These two rows assume a 4:3 image without lens distortion. The model uses the Gazebo value.
The robot's own value comes from `fx` and `fy` in `head_camera.yaml`:

    horizontal = 2 atan(640 / (2 fx))
    vertical   = 2 atan(480 / (2 fy))

The vertical angle in degrees goes into `fovy` of `head_camera`.
