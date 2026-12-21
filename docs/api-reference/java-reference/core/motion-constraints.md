# MotionConstraints

**Package:** `yapl.core`\
**Javadoc:** [`MotionConstraints`](https://javadocs.yassrobotics.com/yapl/yapl/core/MotionConstraints.html)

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

| Field | Units | Default | Rule |
| --- | --- | --- | --- |
| `maxLinearMps` | `m/s` | `4.5` | `> 0` |
| `maxLinearAccelMps2` | `m/s^2` | `6.0` | `> 0` |
| `maxAngularRadPerSec` | `rad/s` | `2*pi` | `> 0` |
| `maxAngularAccelRadPerSec2` | `rad/s^2` | `4*pi` | `> 0` |
| `positionToleranceMeters` | `m` | `0.04` | `> 0` |
| `headingToleranceRad` | `rad` | `0.0436` | `> 0` |
| `terminalHandoffRadiusMeters` | `m` | `1.0` | `>= 0` |
| `stallTimeoutSeconds` | `s` | `5.0` | `>= 0` |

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
