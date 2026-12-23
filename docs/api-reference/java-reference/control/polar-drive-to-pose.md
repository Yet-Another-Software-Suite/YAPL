# PolarDriveToPose

**Package:** `yapl.core.control`\
**Javadoc:** [`PolarDriveToPose`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/control/PolarDriveToPose.html)

Close-in polar pose aligner used for final precision alignment after polyline following or direct `driveToPose` commands. Tracks a convergence hold timer so transient overshoot does not trigger premature arrival. It slows down early enough to stop at the goal (see [`PathSpeedLimits`](path-speed-limits.md)).

```java
import yapl.core.control.PolarDriveToPose;
```

## Constructor and factory

```java
public PolarDriveToPose(
    double distanceKp, double headingKp, double convergenceHoldSeconds)

public static PolarDriveToPose defaultSwerve() // (3.5, 6.0, 0.10)
```

## Methods

* **`reset()`** (`void`): Resets internal velocity state and convergence timer.
* **`seedVelocity(ChassisVelocities currentSpeeds)`** (`void`): Seeds initial velocity for a smooth handoff from polyline following.
* **`calculate(Pose2d currentPose, Pose2d goalPose, MotionConstraints constraints, double dtSeconds, Supplier<OptionalDouble> rotationOverrideRadPerSec)`** (`ChassisVelocities`): Computes field-relative alignment speeds.
* **`isArrived()`** (`boolean`): `true` once pose stays within tolerance for `convergenceHoldSeconds`.
