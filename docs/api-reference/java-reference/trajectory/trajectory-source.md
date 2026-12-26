# TrajectorySource

**Package:** `yapl.core.trajectory`\
**Javadoc:** [`TrajectorySource`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/trajectory/TrajectorySource.html)

Minimal interface implemented by [AutoPath](auto-path.md) and custom trajectory adapters passed to [MotionController.startFollowTrajectory](../core/motion-controller.md).

```java
import yapl.core.trajectory.TrajectorySource;
```

## Methods

* **`sampleAt(double timestampSeconds, boolean flipForRed)`** (`Optional<TrajectorySample>`): Returns interpolated pose and velocities at `timestampSeconds`.
* **`totalTimeSeconds()`** (`double`): Total trajectory duration in seconds.
* **`initialPose(boolean flipForRed)`** (`Optional<Pose2d>`): The pose at the start. You don't need to write this one.
* **`finalPose(boolean flipForRed)`** (`Optional<Pose2d>`): The pose at the end. You don't need to write this one.
