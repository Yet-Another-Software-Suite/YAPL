---
icon: map
description: >-
  Build a static obstacle NavGrid, configure AllianceFlipper and MotionConstraints, and warm up
  YaplMotionController on SystemCore.
---

# Step 2: Build the NavGrid & Controller

With [`DriveInterface`](step-1-drive-interface.md) ready, you now assemble YAPL's brain: an inflated [`NavGrid`](../../how-to/load-navgrid-json.md) of field obstacles, an [`AllianceFlipper`](../../understanding/alliance-flipping-and-inflation.md) for automatic Red-alliance mirroring, and [`YaplMotionController`](../../understanding/pure-fsm-and-polyline-following.md).

## Key Terms on This Page

* **[`NavGrid`](../../how-to/load-navgrid-json.md):** A 2D grid of field cells (`0.10 m` to `0.20 m` squares) marking where static field structures live.
* **Obstacle inflation:** Expanding every static wall in the [`NavGrid`](../../../api-reference/packages/yapl-core-nav.md) outward by your robot's half-diagonal bumper radius plus a small margin so the robot's center point can never clip a wall.
* **[`BitSetThetaStarPathfinder`](../../../api-reference/packages/yapl-core-nav.md):** YAPL's fast any-angle pathfinder that searches the [`NavGrid`](../../../api-reference/packages/yapl-core-nav.md) and produces straight, line-of-sight legs.
* **[`MotionConstraints`](../../../api-reference/packages/yapl-core.md):** Your robot's maximum translation speed, acceleration, rotation speed, and arrival tolerances.
* **`warmup()`:** Pre-runs Java's **JIT** (Just-In-Time) compiler during `robotInit()` so your very first autonomous path on the field has zero cold-start delay.

<figure><img src="../../.gitbook/assets/yapl-architecture.png" alt="YAPL controller pipeline from goal pose through BitSet Theta* pathfinder, PolylineFollower, PolarDriveToPose, and CbfObstacleFilter to DriveInterface"><figcaption><p>YaplMotionController coordinates pathfinding, polyline cruising, final polar alignment, and CBF obstacle clamping inside one predictable loop.</p></figcaption></figure>

{% stepper %}
{% step %}
### Build your inflated `NavGrid`

Create a [`NavGrid`](../../../api-reference/packages/yapl-core-nav.md) sized to the 2027 FRC field (`16.54 m x 8.07 m`, `0.15 m` cell resolution) and add static field structures inflated by your robot's bumper radius (or load one directly from JSON using [How do I load a field NavGrid from JSON?](../../how-to/load-navgrid-json.md)).

```java
import yapl.core.nav.NavGrid;

NavGrid navGrid = new NavGrid(16.54, 8.07, 0.15);
// Example: static center field structure inflated by 0.48 m bumper radius
navGrid.addStaticRect(7.4, 3.2, 9.1, 4.9, 0.48);
```

**Check it:** Confirm `navGrid.isStaticBlocked(navGrid.worldToCol(8.2), navGrid.worldToRow(4.0))` returns `true`, while a clear starting pose like `(1.5, 4.0)` returns `false`.
{% endstep %}

{% step %}
### Create `YaplMotionController` and call `warmup()`

Assemble [`BitSetThetaStarPathfinder`](../../../api-reference/packages/yapl-core-nav.md), [`AllianceFlipper`](../../../api-reference/packages/yapl-core.md), [`PolylineFollower`](../../../api-reference/packages/yapl-core-control.md), [`PolarDriveToPose`](../../../api-reference/packages/yapl-core-control.md), and [`CbfObstacleFilter`](../../../api-reference/packages/yapl-core-safety.md), then call `controller.warmup()` once during robot startup:

```java
package first.robot;

import yapl.core.AllianceFlipper;
import yapl.core.YaplMotionController;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.safety.CbfObstacleFilter;

public final class YaplFactory {
  private YaplFactory() {}

  public static YaplMotionController createController(NavGrid navGrid) {
    var pathfinder = new BitSetThetaStarPathfinder(navGrid);
    var flipper = new AllianceFlipper(16.54, 8.07, AllianceFlipper.FlipMode.ROTATIONAL_180);

    var controller =
        new YaplMotionController(
            pathfinder,
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            flipper);

    // Pre-warm JVM bytecode at boot so Autonomous Match 1 has zero JIT lag.
    controller.warmup();
    return controller;
  }
}
```

**Check it:** Run `./gradlew compileJava` and verify `controller.warmup()` finishes in a few milliseconds during simulation startup without throwing.
{% endstep %}
{% endstepper %}

## Troubleshooting

| Symptom | Likely Cause | Fix |
| --- | --- | --- |
| `startPathfindToPose(...)` fails to find a path | Start or goal pose sits inside an inflated obstacle cell | Reduce inflation margin slightly or move the goal pose outside the blocked zone. |
| First auto path lags by 20 to 50 ms on SystemCore | `controller.warmup()` was not called at robot startup | Call `controller.warmup()` once in `Robot` constructor before matches begin. |
| Red alliance paths mirror left-to-right instead of rotating 180 deg | Wrong [`AllianceFlipper.FlipMode`](../../../api-reference/packages/yapl-core.md) for the season's field symmetry | Check the season manual and pick `ROTATIONAL_180` or `MIRROR_X` (see [Alliance Flipping & NavGrid Inflation](../../understanding/alliance-flipping-and-inflation.md)). |

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
