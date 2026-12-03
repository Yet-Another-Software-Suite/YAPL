---
icon: map
description: >-
  Load a field NavGrid from JSON, configure YaplMotionController with YAMS-style telemetry,
  and warm up the pathfinder on SystemCore.
---

# Step 2: Load the NavGrid & Build the Controller

With [`DriveInterface`](step-1-drive-interface.md) ready, you now load your field obstacle map from JSON and assemble [`YaplMotionController`](../../understanding/pure-fsm-and-polyline-following.md) with built-in telemetry.

## Key terms on this page

* **[`NavGrid`](../../how-to/load-navgrid-json.md):** A 2D grid of field cells (`0.10 m` to `0.25 m` squares) marking where static field walls live.
* **[`NavGridJsonLoader`](../../../api-reference/packages/yapl-core-nav.md):** Zero-dependency parser that loads `navgrid.json` from your `src/main/deploy/` folder at startup.
* **Obstacle inflation:** Expanding every static wall outward by your robot's half-diagonal bumper radius plus a small margin so your bumpers never clip a wall.
* **[`TelemetryVerbosity`](../../../api-reference/packages/yapl-core-telemetry.md):** Controls how much data YAPL publishes to NT4 (`LOW`, `MID`, or `HIGH` with live tuning), matching YAMS.
* **`warmup()`:** Pre-runs Java's JIT compiler at boot so your first autonomous path has zero cold-start lag.

<figure><img src="../../.gitbook/assets/yapl-standalone-architecture.png" alt="YAPL controller pipeline from goal pose through BitSet Theta* pathfinder, PolylineFollower, PolarDriveToPose, and CbfObstacleFilter to DriveInterface"><figcaption><p>YaplMotionController coordinates pathfinding, polyline cruising, close-in alignment, and CBF obstacle clamping in one loop.</p></figcaption></figure>

{% stepper %}
{% step %}
### Put `navgrid.json` in `src/main/deploy/yapl/`

Export `navgrid.json` from [YAPL Studio](../../how-to/use-yapl-studio.md) or place your season obstacle file at `src/main/deploy/yapl/navgrid.json`. Loading from JSON lets you update field obstacles without recompiling Java.

**Check it:** Confirm `src/main/deploy/yapl/navgrid.json` exists and contains `field_size`, `nodeSizeMeters`, and `grid` (or `obstacles`).
{% endstep %}

{% step %}
### Load the `NavGrid` from JSON at startup

Read `navgrid.json` once during robot initialization (never inside your 20 ms periodic loop):

```java
import java.io.IOException;
import java.nio.file.Path;
import org.wpilib.system.Filesystem;
import yapl.core.nav.NavGrid;
import yapl.core.nav.NavGridJsonLoader;

Path navgridPath = Filesystem.getDeployDirectory().toPath().resolve("yapl/navgrid.json");
NavGrid navGrid = NavGridJsonLoader.fromPath(navgridPath);
```

Need to add a quick obstacle in code for a unit test? You can still call `navGrid.addStaticRect(minX, minY, maxX, maxY, inflationMeters)` on any loaded or newly constructed `NavGrid`.

**Check it:** Print `navGrid.getCols()`, `navGrid.getRows()`, and `navGrid.getCellSizeMeters()` at startup and confirm they match your field dimensions.
{% endstep %}

{% step %}
### Build `YaplMotionController` with telemetry and call `warmup()`

Wire [`BitSetThetaStarPathfinder`](../../../api-reference/packages/yapl-core-nav.md), [`AllianceFlipper`](../../understanding/alliance-flipping-and-inflation.md), [`PolylineFollower`](../../../api-reference/packages/yapl-core-control.md), [`PolarDriveToPose`](../../../api-reference/packages/yapl-core-control.md), and [`CbfObstacleFilter`](../../../api-reference/packages/yapl-core-safety.md), then attach `.withTelemetry("YAPL", TelemetryVerbosity.HIGH)` and call `warmup()`:

```java
package first.robot;

import java.io.IOException;
import java.nio.file.Path;
import java.util.function.BooleanSupplier;
import org.wpilib.system.Filesystem;
import yapl.core.AllianceFlipper;
import yapl.core.YaplMotionController;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.nav.NavGridJsonLoader;
import yapl.core.safety.CbfObstacleFilter;
import yapl.core.telemetry.TelemetryVerbosity;

public final class YaplFactory {
  private YaplFactory() {}

  public static YaplMotionController createController(BooleanSupplier shouldFlipAlliance) {
    Path navgridPath = Filesystem.getDeployDirectory().toPath().resolve("yapl/navgrid.json");
    NavGrid navGrid;
    try {
      navGrid = NavGridJsonLoader.fromPath(navgridPath);
    } catch (IOException e) {
      throw new IllegalStateException("Failed to load NavGrid from " + navgridPath, e);
    }

    var pathfinder = new BitSetThetaStarPathfinder(navGrid);
    var flipper = new AllianceFlipper(16.54, 8.07, AllianceFlipper.FlipMode.ROTATIONAL_180);

    var controller =
        new YaplMotionController(
                pathfinder,
                PolylineFollower.defaultSwerve(),
                PolarDriveToPose.defaultSwerve(),
                CbfObstacleFilter.defaultFilter(),
                flipper,
                shouldFlipAlliance)
            .withTelemetry("YAPL", TelemetryVerbosity.HIGH);

    // Pre-warm JVM bytecode at boot so Autonomous Match 1 has zero JIT lag.
    controller.warmup();
    return controller;
  }
}
```

**Check it:** Run `./gradlew compileJava` and confirm `controller.warmup()` finishes in a few milliseconds during simulation startup without throwing.
{% endstep %}
{% endstepper %}

## Troubleshooting

* **`NoSuchFileException` on SystemCore:** Confirm `navgrid.json` sits at `src/main/deploy/yapl/navgrid.json` and redeploy your robot code.
* **`startPathfindToPose(...)` returns `NO_PATH`:** Your start or goal pose sits inside an inflated obstacle cell. Reduce inflation margin slightly or move the goal outside the blocked zone.
* **First auto path lags by 20 to 50 ms on SystemCore:** Call `controller.warmup()` once in your `Robot` constructor before matches begin.
* **Red alliance paths mirror left-to-right instead of rotating 180 deg:** Pick `ROTATIONAL_180` or `MIRROR_X` to match the season field manual (see [Alliance Flipping & NavGrid Inflation](../../understanding/alliance-flipping-and-inflation.md)).
