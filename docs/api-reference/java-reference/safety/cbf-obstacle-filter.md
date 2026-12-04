# CbfObstacleFilter

**Package:** `yapl.core.safety`\
**Javadoc:** [`CbfObstacleFilter`](https://javadocs.yassrobotics.com/yapl/yapl/core/safety/CbfObstacleFilter.html)

Fast Control Barrier Function (CBF) velocity filter that projects desired field velocities onto the safe half-space outside every `CircularObstacle`. Used internally by [MotionController](../core/motion-controller.md).

```java
import yapl.core.safety.CbfObstacleFilter;
import yapl.core.safety.CbfObstacleFilter.CircularObstacle;
```

## Constructor and factory

```java
public CbfObstacleFilter(double alpha)
public static CbfObstacleFilter defaultFilter() // alpha = 1.0
```

* **`alpha`**: barrier decay rate (`> 0`). Higher values allow closer approach before slowing.

## Methods

| Method | Returns | Description |
| --- | --- | --- |
| `filter(Translation2d robotPos, ChassisVelocities desired, List<CircularObstacle> obstacles, double maxLinearMps)` | `ChassisVelocities` | Projects `desired` onto safe velocities while preserving `omega` |
