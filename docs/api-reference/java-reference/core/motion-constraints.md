# MotionConstraints

**Package:** `yapl.core`\
**Javadoc:** [`MotionConstraints`](https://javadocs.yassrobotics.com/yapl/yapl/core/MotionConstraints.html)

Immutable `record` holding velocity limits, acceleration limits, arrival tolerances, handoff radius, and stall timeout for [MotionController](motion-controller.md). All numeric fields are validated at construction.

```java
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

| Field | Units | Default (`defaultSwerve()`) | Rule |
| --- | --- | --- | --- |
| `maxLinearMps` | `m/s` | `4.5` | `> 0` |
| `maxLinearAccelMps2` | `m/s^2` | `6.0` | `> 0` |
| `maxAngularRadPerSec` | `rad/s` | `2*pi` (`360 deg/s`) | `> 0` |
| `maxAngularAccelRadPerSec2` | `rad/s^2` | `4*pi` (`720 deg/s^2`) | `> 0` |
| `positionToleranceMeters` | `m` | `0.04` | `> 0` |
| `headingToleranceRad` | `rad` | `0.0436` (`2.5 deg`) | `> 0` |
| `terminalHandoffRadiusMeters` | `m` | `1.0` | `>= 0` |
| `stallTimeoutSeconds` | `s` | `5.0` | `>= 0` |

## Factory methods

| Method | Returns | Description |
| --- | --- | --- |
| `defaultSwerve()` | `MotionConstraints` | Returns conservative competition swerve defaults |
