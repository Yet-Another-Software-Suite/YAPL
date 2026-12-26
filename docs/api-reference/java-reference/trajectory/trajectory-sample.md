# TrajectorySample

**Package:** `yapl.core.trajectory`\
**Javadoc:** [`TrajectorySample`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/trajectory/TrajectorySample.html)

Immutable `record` representing a single field-relative state along a [TrajectorySource](trajectory-source.md).

```java
import yapl.core.trajectory.TrajectorySample;
```

## Record components

```java
public record TrajectorySample(
    double timestampSeconds, Pose2d pose, ChassisVelocities fieldVelocities)
```

* **`timestampSeconds`**: sample time in seconds (`>= 0`, finite).
* **`pose`**: desired field-relative `Pose2d`.
* **`fieldVelocities`**: feedforward field-relative `ChassisVelocities`.
