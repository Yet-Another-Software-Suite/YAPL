---
icon: map
description: Put a wall on the map and build the controller that drives around it.
---

# Step 2: Build the NavGrid & Controller

YAPL needs a map before it can plan. In this step you make a map with one wall on each half of the field. Then you build the [`MotionController`](../../../api-reference/java-reference/core/motion-controller.md) that uses it.

## Words on this page

* [**`NavGrid`**](../../../api-reference/java-reference/nav/nav-grid.md): the field map, cut into small squares called cells. Here each cell is 0.10 m wide.
* **Inflation:** making each wall bigger on the map by the size of your robot. YAPL plans for the robot's center, so this keeps the bumpers off the wall.
* **Alliance flip:** you write poses for Blue, and YAPL turns them around when you are on Red.
* **Telemetry:** values the robot sends to your laptop while it runs.
* **`warmup()`:** plans one path at startup, so the first real one is quicker.

{% stepper %}
{% step %}
### Create the factory class

Make a file called `YaplFactory.java`, next to `Robot.java`:

```java
package first.robot;

import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import yapl.core.AllianceFlipper;
import yapl.core.MotionController;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.safety.CbfObstacleFilter;
import yapl.core.telemetry.TelemetryVerbosity;

public final class YaplFactory {
  private static final double FIELD_LENGTH_METERS = 16.541;
  private static final double FIELD_WIDTH_METERS = 8.069;
  private static final double CELL_SIZE_METERS = 0.10;

  // Placeholder: half the diagonal of a 0.80 m square robot, plus 0.05 m of margin.
  private static final double INFLATION_METERS = Math.hypot(0.40, 0.40) + 0.05;

  private YaplFactory() {}

  public static NavGrid createNavGrid() {
    var navGrid = new NavGrid(FIELD_LENGTH_METERS, FIELD_WIDTH_METERS, CELL_SIZE_METERS);
    // Placeholder wall on the Blue half, and its rotated twin on the Red half.
    navGrid.addStaticRect(3.3, -1.0, 4.3, 1.0, INFLATION_METERS);
    navGrid.addStaticRect(-4.3, -1.0, -3.3, 1.0, INFLATION_METERS);
    return navGrid;
  }

  public static MotionController createController() {
    var controller =
        new MotionController(
                new BitSetThetaStarPathfinder(createNavGrid()),
                PolylineFollower.defaultSwerve(),
                PolarDriveToPose.defaultSwerve(),
                CbfObstacleFilter.defaultFilter(),
                new AllianceFlipper(
                    FIELD_LENGTH_METERS,
                    FIELD_WIDTH_METERS,
                    AllianceFlipper.FlipMode.ROTATIONAL_180),
                YaplFactory::isRedAlliance)
            .withTelemetry("YAPL", TelemetryVerbosity.HIGH);
    controller.warmup();
    return controller;
  }

  private static boolean isRedAlliance() {
    return MatchState.getAlliance().filter(alliance -> alliance == Alliance.RED).isPresent();
  }
}
```

**Check it:** run `./gradlew build`. It says `BUILD SUCCESSFUL`.

If it does not:

* **`cannot find symbol: class MatchState`:** the project is on an older WPILib. Set GradleRIO to `2027.1-1.0-beta`.
* **`incompatible types`:** the arguments of `new MotionController(...)` are in the wrong order. Compare them with the code above.
{% endstep %}

{% step %}
### Match the numbers to your robot

Change the placeholders in `YaplFactory` when you have real sizes:

* **`INFLATION_METERS`:** use `Math.hypot(length / 2, width / 2) + 0.05`, with your bumper length and width in meters.
* **`addStaticRect(minX, minY, maxX, maxY, inflation)`:** two opposite corners of a wall. The first wall here runs from `x` 3.3 to 4.3 and `y` -1 to 1.
* **`ROTATIONAL_180`:** the Red half is the Blue half turned around. Some games mirror the field instead: use `MIRROR_X` for those.

**Check it:** both walls use the same inflation, and your robot's half diagonal is smaller than it. For the 0.80 m placeholder robot, that is 0.57 m against 0.62 m.

If you are not sure about a size:

* **You don't have bumpers yet:** use the frame size plus 0.08 m on each side.
* **You are not sure how the field flips:** check the game manual's field drawing. More in [Alliance flipping and inflation](../../understanding/alliance-flipping-and-inflation.md).
{% endstep %}
{% endstepper %}

A real field has more walls than this. You can draw them in a file instead: [How do I load a field NavGrid from JSON?](../../how-to/load-navgrid-json.md)
