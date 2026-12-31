# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Indian School of Space and Robotics (ISSR)
"""Run the trials of run.py inside the ISSR arena and keep every movement, for film.py.

    python experiments/008-ball-kick/record.py <folder>

Writes one .npz a trial to the folder and results-arena.json here. The physics and the program are those of run.py;
only what the head camera sees differs: dark floor and ISSR boards instead of a pale floor.
"""
import json
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import run  # noqa: E402
from issr_ainex.arena import arena_model  # noqa: E402
from issr_ainex.robot import SimRobot  # noqa: E402
from issr_ainex.vision import SIZE, set_field_of_view  # noqa: E402

JOBS = [(n, None, SIZE) for n in range(20)] + [(n, 120, SIZE) for n in range(5)]


def name(number, view):
    return f'trial-{number:02d}{"-wide" if view else ""}.npz'


class Recorded(SimRobot):
    """Keeps the state, the leg torque, what the program says and where it thinks the ball is, 100 times a second."""

    def __init__(self, *args, **kwargs):
        self.log, self.events, self.seen = [], [], [np.nan, np.nan]
        super().__init__(*args, **kwargs)

    def step(self):
        super().step()
        d = self.data
        self.log.append(np.r_[d.time, d.qpos, d.actuator_force[self._leg_a], self.seen])


class Watched(run.Kicker):
    @property
    def say(self):
        return self._tell

    @say.setter
    def say(self, tell):
        def both(text):
            self.robot.events.append((float(self.robot.data.time), text))
            tell(text)
        self._tell = both

    def see(self):
        ball = super().see()
        self.robot.seen = [np.nan, np.nan] if ball is None else list(ball[:2])
        return ball


def record(job):
    folder, number, view, size = job
    kept = []

    def make(distance, angle, view=None):
        robot = Recorded(model=arena_model(run.SCENE))
        kept.append(robot)
        if view:
            set_field_of_view(robot, view)
        adr = int(robot.model.joint('ball').qposadr[0])
        robot.data.qpos[adr:adr + 3] = distance * np.cos(angle), distance * np.sin(angle), run.RADIUS
        return robot
    run.make, run.Kicker = make, Watched
    row = run.trial(number, view, size)
    log = np.array(kept[0].log)
    nq = kept[0].model.nq
    np.savez_compressed(Path(folder) / name(number, view), t=log[:, 0], qpos=log[:, 1:1 + nq], torque=log[:, 1 + nq:13 + nq],
                        seen=log[:, 13 + nq:], events=json.dumps(kept[0].events), row=json.dumps(row))
    return row


if __name__ == '__main__':
    folder = Path(sys.argv[1])
    folder.mkdir(parents=True, exist_ok=True)
    with Pool(3) as pool:
        rows = []
        for row in pool.imap(record, [(str(folder), *job) for job in JOBS]):
            rows.append(row)
            print({k: row[k] for k in ('trial', 'view_deg', 'found', 'reached', 'kicked', 'fell', 'ball_travel_m', 'time_s')}, flush=True)
    (HERE / 'results-arena.json').write_text(json.dumps(rows, indent=1) + '\n')
