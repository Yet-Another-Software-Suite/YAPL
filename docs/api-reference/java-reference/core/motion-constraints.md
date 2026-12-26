# MotionConstraints

**Package:** `yapl.core`\
**Javadoc:** [`MotionConstraints`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/MotionConstraints.html)

Immutable `record` holding velocity limits, acceleration limits, arrival tolerances, handoff radius, and stall timeout for [MotionController](motion-controller.md). All numeric fields are validated at construction.

```java
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;

import yapl.core.MotionConstraints;
```

## Record components

```java
public record MotionConstraints(
    double maxLinearMps,
    double maxLinearAccelMps2,
    double maxAngularRadPerSec,
    double maxAngularAccelRadPerSec2,
    double positionToleranceMeters,
    double headingToleranceRad,
    double terminalHandoffRadiusMeters,
    double stallTimeoutSeconds)
```

* **`maxLinearMps`** (4.5 m/s): must be `> 0`.
* **`maxLinearAccelMps2`** (6.0 m/s^2): must be `> 0`.
* **`maxAngularRadPerSec`** (2*pi rad/s): must be `> 0`.
* **`maxAngularAccelRadPerSec2`** (4*pi rad/s^2): must be `> 0`.
* **`positionToleranceMeters`** (0.04 m): must be `> 0`.
* **`headingToleranceRad`** (0.0436 rad): must be `> 0`.
* **`terminalHandoffRadiusMeters`** (1.0 m): must be `>= 0`.
* **`stallTimeoutSeconds`** (5.0 s): must be `>= 0`.

## Factory methods

* **`defaultSwerve()`** (`MotionConstraints`): Returns competition swerve defaults (`4.5 m/s`, `6.0 m/s^2`, `360 deg/s`, `720 deg/s^2`, `0.04 m`, `2.5 deg`, `1.0 m`, `5.0 s`).
* **`of(LinearVelocity, LinearAcceleration, AngularVelocity, AngularAcceleration, Distance, Angle, Distance, Time)`** (`MotionConstraints`): Creates constraints from unit-safe WPILib 2027 `Measure` types.
* **`builder()`** (`MotionConstraints.Builder`): Starts a fluent `Measure` builder initialized with `defaultSwerve()`.

## Builder methods (`Measure` setters)

* **`maxLinearVelocity(LinearVelocity velocity)`** (`Builder`): Overrides the linear speed cap.
* **`maxLinearAcceleration(LinearAcceleration acceleration)`** (`Builder`): Overrides the linear acceleration cap.
* **`maxAngularVelocity(AngularVelocity velocity)`** (`Builder`): Overrides the angular speed cap.
* **`maxAngularAcceleration(AngularAcceleration acceleration)`** (`Builder`): Overrides the angular acceleration cap.
* **`positionTolerance(Distance tolerance)`** (`Builder`): Overrides the translation arrival tolerance.
* **`headingTolerance(Angle tolerance)`** (`Builder`): Overrides the heading arrival tolerance.
* **`terminalHandoffRadius(Distance radius)`** (`Builder`): Overrides the close-in polar alignment handoff radius.
* **`stallTimeout(Time timeout)`** (`Builder`): Overrides the blocked-progress timeout.
* **`build()`** (`MotionConstraints`): Returns the validated `MotionConstraints` instance.

## Example

```java
MotionConstraints scoringConstraints =
    MotionConstraints.builder()
        .maxLinearVelocity(MetersPerSecond.of(3.8))
        .maxLinearAcceleration(MetersPerSecondPerSecond.of(5.0))
        .positionTolerance(Meters.of(0.03))
        .headingTolerance(Degrees.of(2.0))
        .build();
```
