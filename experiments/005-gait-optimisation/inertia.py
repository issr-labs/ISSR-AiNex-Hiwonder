"""The chosen gait with other values of servo inertia. Writes trials-inertia.csv. About 1 minute."""
import csv
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from issr_ainex.gait import Gait, GaitWalker  # noqa: E402
from issr_ainex.robot import SimRobot  # noqa: E402

CHOSEN = Gait(step_length=0.03, period=0.4, lift=0.02, sway=0.01, drop=0.035)
RATED = 3.43  # Nm, the listed torque of the leg servo


def trial(inertia, friction, yaw):
    robot = SimRobot()
    robot.model.dof_armature[robot._leg_v] = inertia
    robot.model.geom("floor").friction[0] = friction
    robot.reset(yaw=yaw)
    walker = GaitWalker(robot, CHOSEN)
    walker.stand(1)
    over = []
    robot.on_step = lambda r: over.append(np.mean(abs(r.data.actuator_force[r._leg_a]) > RATED))
    walker.advance(1.5)
    start = robot.position.copy()
    walker.advance(6)
    speed = np.hypot(*(robot.position - start)[:2]) / 6
    return bool(robot.fallen), round(float(speed), 4), round(float(np.mean(over)), 4)


if __name__ == "__main__":
    rng = np.random.default_rng(5)
    rows = []
    for inertia in (0.1, 0.05, 0.02, 0.01, 0.004):
        for _ in range(5):
            friction, yaw = round(rng.uniform(0.4, 1.2), 4), round(rng.uniform(-np.pi, np.pi), 4)
            rows.append((inertia, friction, yaw, *trial(inertia, friction, yaw)))
        mine = [r for r in rows if r[0] == inertia]
        print(inertia, "falls", sum(r[3] for r in mine), "speed %.3f" % np.mean([r[4] for r in mine]),
              "over rated torque %.0f%%" % (100 * np.mean([r[5] for r in mine])), flush=True)
    with open(HERE / "trials-inertia.csv", "w", newline="") as f:
        csv.writer(f).writerows([("inertia", "friction", "yaw", "fell", "speed", "over_rated_torque"), *rows])
