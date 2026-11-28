---
icon: map
---

# Step 2: Build the NavGrid & Controller

**Goal:** Create a field obstacle grid, configure your robot's speed limits, and build a single reusable `YaplMotionController`.

{% stepper %}
{% step %}
### Define your field obstacles in a `NavGrid`

Create a `NavGrid` covering the 16.54 m × 8.21 m field (e.g. 0.20 m cells) and add static obstacles inflated by your robot's bumper half-diagonal (~0.55 m):

```java
import yapl.core.nav.NavGrid;

NavGrid grid = new NavGrid(16.54, 8.21, 0.20);
// Add a central field structure inflated by 0.55 m bumper clearance
grid.addStaticRect(4.0, 3.2, 5.2, 5.0, 0.55);
```
{% endstep %}

{% step %}
### Create `YaplMotionController` and call `warmup()`

Construct the controller once in `RobotContainer` (or your drive subsystem) and call `warmup()` during `robotInit()` so Java JIT-compiles the Theta* inner loop *before* autonomous starts:

```java
import yapl.core.AllianceFlipper;
import yapl.core.AllianceFlipper.FlipMode;
import yapl.core.YaplMotionController;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.safety.CbfObstacleFilter;

YaplMotionController controller = new YaplMotionController(
    new BitSetThetaStarPathfinder(grid),
    PolylineFollower.defaultSwerve(),
    PolarDriveToPose.defaultSwerve(),
    CbfObstacleFilter.defaultFilter(),
    new AllianceFlipper(16.54, 8.21, FlipMode.ROTATIONAL_180),
    () -> isRedAlliance()
);

controller.warmup(); // Eliminates first-path JIT lag!
```
{% endstep %}

{% step %}
### Choose your `MotionConstraints`

Start with `MotionConstraints.defaultSwerve()`, or pass custom limits when carrying a raised elevator so your robot won't tip:

```java
import yapl.core.MotionConstraints;

MotionConstraints safeScoring = new MotionConstraints(
    3.2,                      // maxLinearMps
    3.5,                      // maxLinearAccelMps2
    Math.toRadians(270.0),    // maxAngularRadPerSec
    Math.toRadians(540.0),    // maxAngularAccelRadPerSec2
    0.05,                     // positionToleranceMeters
    Math.toRadians(3.0),      // headingToleranceRad
    0.80,                     // terminalHandoffRadiusMeters
    5.0                       // stallTimeoutSeconds
);
```
{% endstep %}
{% endstepper %}

## Check it

Run `./gradlew test` (or start simulation) and confirm `controller.warmup()` completes in under 5 ms with no `IllegalArgumentException`.

## If it did not work

* **`IllegalArgumentException` from `addStaticRect`:** Make sure `minX <= maxX` and `minY <= maxY` and all coordinates are finite.
* **Pathfinder returns `NO_PATH`:** Check that your start and goal poses are not inside an inflated static obstacle.
