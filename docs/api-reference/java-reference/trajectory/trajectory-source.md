# TrajectorySource

**Package:** `yapl.core.trajectory`\
**Javadoc:** [`TrajectorySource`](https://javadocs.yassrobotics.com/yapl/yapl/core/trajectory/TrajectorySource.html)

Minimal interface implemented by [AutoPath](auto-path.md) and custom trajectory adapters passed to [MotionController.startFollowTrajectory](../core/motion-controller.md).

```java
import yapl.core.trajectory.TrajectorySource;
```

## Methods

| Method | Returns | Description |
| --- | --- | --- |
| `sampleAt(double timestampSeconds, boolean flipForRed)` | `Optional<TrajectorySample>` | Returns interpolated pose and velocities at `timestampSeconds` |
| `totalTimeSeconds()` | `double` | Total trajectory duration in seconds |
