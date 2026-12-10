# Pick-up survey

## Overview

| trials | run | blocked | lifted | lifted share | failure rate |
| --- | --- | --- | --- | --- | --- |
| 6 | 6 | 0 | 3 | 50% | 50% |

## By object (lowest lifted share first)

| object | run | lifted | lifted share | most common failure | median grasp offset | median tilt |
| --- | --- | --- | --- | --- | --- | --- |
| DISHWASHER_TAB | 3 | 0 | 0% | motion stalled in PickUpAction › GraspingAction › ReachAction (3) | – | – |
| BREAKFAST_CEREAL | 3 | 3 | 100% |  | 9 mm | 16° |

## Failure reasons

| reason | trials | share of run | objects most hit | most named |
| --- | --- | --- | --- | --- |
| motion stalled in PickUpAction › GraspingAction › ReachAction | 3 | 50% | DISHWASHER_TAB (3) | CartesianPose/position (3) |

## By distance (m)

| distance (m) | run | blocked | lifted | lifted share | most common failure |
| --- | --- | --- | --- | --- | --- |
| 0.45 | 2 | 0 | 1 | 50% | motion stalled in PickUpAction › GraspingAction › ReachAction (1) |
| 0.55 | 2 | 0 | 1 | 50% | motion stalled in PickUpAction › GraspingAction › ReachAction (1) |
| 0.65 | 2 | 0 | 1 | 50% | motion stalled in PickUpAction › GraspingAction › ReachAction (1) |

![outcomes_per_object](outcomes_per_object.png)

![standing_poses](standing_poses.png)

![lifted_by_object_and_distance](lifted_by_object_and_distance.png)
