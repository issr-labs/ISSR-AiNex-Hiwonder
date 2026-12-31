# Experiments

One folder per experiment, numbered in order: `NNN-short-name/`, started from [`TEMPLATE/`](TEMPLATE/).
A number is never reused, so a citation stays valid.

<!-- experiments: made by tools/make_index.py -->

### Movement

| No. | Question | Answer |
|---|---|---|
| [004](004-walking/) | [Does it walk where it is told?](004-walking/) | Forwards yes, sideways hardly. |
| [005](005-gait-optimisation/) | [How fast can it walk?](005-gait-optimisation/) | 0.13 to 0.25 m/s, depending on the inertia of the servo gears. |
| [006](006-actions-and-steps/) | [Can it dance, climb a step and cross a hurdle?](006-actions-and-steps/) | It waves, bows, squats and dances without a fall in 40 tries. |
| [013](013-jump/) | [How high can it jump?](013-jump/) | About 31 mm, landing on both feet in 100 of 100 trials. |
| [014](014-backflip/) | [What would it need to do a backflip?](014-backflip/) | Much stronger leg servos. |
| [015](015-dead-motor/) | [One leg motor dies while walking. Does it fall?](015-dead-motor/) | Mostly yes, if the motor goes limp: 89 falls in 120 trials. |
| [016](016-rough-ground/) | [How rough can the ground be?](016-rough-ground/) | Tiles up to 6 mm high and slopes of 4° in any direction: no falls in 20 walks each. |
| [001](001-standing-push/) | [How hard a push can it take standing still?](001-standing-push/) | A 0.1 s push of 9 N from the front, 12 N from behind or 13.5 N from the side. |

### Seeing

| No. | Question | Answer |
|---|---|---|
| [007](007-colour-tracking/) | [How fast can a ball move before it loses sight of it?](007-colour-tracking/) | With the head alone it still follows a ball at 320° a second, though 23° behind. |
| [008](008-ball-kick/) | [Can it find a ball and kick it?](008-ball-kick/) | Yes, in 20 of 20 trials, using only the camera in its head (95% interval: at least 83%). |
| [009](009-line-following/) | [Can it follow a line on the floor?](009-line-following/) | Straight lines, bends and a 90° corner, within about 2 cm on average. |

### Hands

| No. | Question | Answer |
|---|---|---|
| [010](010-pick-and-place/) | [Can it pick up a block it sees and put it on a tray?](010-pick-and-place/) | Yes, 60 of 60 times (95% interval: at least 94%), for a 30 mm block inside a 20 × 30 mm patch in front of it. |
| [011](011-colour-sorting/) | [Can it sort blocks by colour?](011-colour-sorting/) | Yes. 30 of 30 blocks went to the tray of their colour (95% interval: at least 88%). |
| [012](012-carry-to-bin/) | [Can it carry a block while walking and drop it in a bin?](012-carry-to-bin/) | Yes, 36 of 36 times (95% interval: at least 90%). |

### Build and program your own

| No. | Question | Answer |
|---|---|---|
| [017](017-servo-load/) | [Which servo does a robot this size need?](017-servo-load/) | For slow squats 1.1 Nm is enough. |
| [003](003-sim-to-robot/) | [What must be right for a walk to carry over to the robot?](003-sim-to-robot/) | The inertia of the servo gears. |
| [002](002-urdf-to-mujoco/) | [Is the simulated robot the same as Hiwonder's robot description?](002-urdf-to-mujoco/) | Yes. In 2,000 random poses no link is more than 0.2 nanometres away from where Hiwonder's file puts it, and all masses are equal. |

<!-- end of experiments -->

