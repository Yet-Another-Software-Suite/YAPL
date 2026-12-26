# CbfObstacleFilter

**Package:** `yapl.core.safety`\
**Javadoc:** [`CbfObstacleFilter`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/safety/CbfObstacleFilter.html)

Control Barrier Function (CBF) velocity filter that projects desired field velocities onto the safe half-space outside every `CircularObstacle`. Used internally by [MotionController](../core/motion-controller.md).

```java
import yapl.core.safety.CbfObstacleFilter;
import yapl.core.safety.CbfObstacleFilter.CircularObstacle;
```

## Constructor and factory

```java
public CbfObstacleFilter(double alpha)
public static CbfObstacleFilter defaultFilter() // alpha = 1.0
```

* **`alpha`**: barrier decay rate (`> 0`). Higher values let the robot get closer before it slows down.

If an obstacle is straight ahead, the robot stops in front of it. It only slides past when the obstacle is a little to one side.

## Methods

* **`filter(Translation2d robotPos, ChassisVelocities desired, List<CircularObstacle> obstacles, double maxLinearMps)`** (`ChassisVelocities`): Projects `desired` onto safe velocities while preserving `omega`.
