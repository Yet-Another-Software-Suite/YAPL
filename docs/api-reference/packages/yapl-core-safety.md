# `yapl.core.safety`

Public API types in `yapl.core.safety` (1 types).

## `CbfObstacleFilter` (`class`)

Zero-solver Control Barrier Function (CBF) safety filter (Singletary &amp; Ames) using bounded alternating half-space projection with fail-closed stop on infeasible multi-obstacle pinches.

**Key constructors and methods:**

- `CbfObstacleFilter(double alpha)`
- `CbfObstacleFilter defaultFilter()`
- `ChassisVelocities filter( Translation2d robotPos, ChassisVelocities desired, List<CircularObstacle> obstacles, double...`
