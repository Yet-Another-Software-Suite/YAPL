# `yapl.core.safety`

Real-time **CBF** (Control Barrier Function) velocity safety filters that deflect your robot cleanly around stationary and moving obstacles at 50 to 250 Hz. See [How do I avoid dynamic opponents with CBF?](../../documentation/how-to/avoid-dynamic-obstacles-cbf.md).

## `CbfObstacleFilter`

Circular-obstacle CBF velocity filter with fail-closed non-finite (`NaN`/`Infinity`) and center-overlap guards:

* `CircularObstacle(Translation2d center, double clearanceRadiusMeters)`
* `CbfObstacleFilter(double alpha)` / `CbfObstacleFilter.defaultFilter()`
* `filter(...)`: Projects desired `ChassisVelocities` onto the closest safe velocity that preserves forward invariance around every obstacle circle.

## `AttcCbfSafetyFilter`

**aTTC-CBF** (adversarial Time-to-Collision Control Barrier Function) filter using velocity-bounded reachability tubes for fast moving defenders:

* `AdversarialObstacle` record (center, `vx`, `vy`, clearance radius)
* `AttcCbfSafetyFilter(double alphaGain, double horizonSec, double maxSpeedMps)`
* `effectiveTubeRadiusMeters(AdversarialObstacle obs)`: Returns the velocity-expanded reachability tube radius.
* `filter(...)`: Clamps desired `ChassisVelocities` safely around moving opponents; fails closed to zero on non-finite inputs.
