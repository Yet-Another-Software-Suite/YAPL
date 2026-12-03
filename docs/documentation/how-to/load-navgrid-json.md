---
icon: map-location-dot
description: >-
  Load static field obstacle maps from navgrid.json at robot startup on SystemCore, or export
  a YAPL NavGrid back to external path generators's navgrid.json format.
---

# How do I load a field NavGrid from JSON?

A **[`NavGrid`](../../api-reference/packages/yapl-core-nav.md)** is a 2D occupancy grid of static field walls and structures, inflated outward by your robot's bumper radius so YAPL's pathfinder never plans a path that clips a field wall. Loading it from JSON in `src/main/deploy/` lets you update field obstacles without recompiling Java.

## Key Terms on This Page

* **[`NavGrid`](../../api-reference/packages/yapl-core-nav.md):** 2D boolean grid (`cols x rows`) separating permanent static walls from temporary dynamic obstacles.
* **[`NavGridJsonLoader`](../../api-reference/packages/yapl-core-nav.md):** Pure-Java parser that reads `navgrid.json` (external path generators format or YAPL format) with zero third-party JSON JARs.
* **Deploy directory (`Filesystem.getDeployDirectory()`):** The folder WPILib copies onto **SystemCore** (or reads locally during desktop simulation).
* **[`external path generatorsConfigSync.exportNavGridJson`](../../api-reference/packages/yapl-core-config.md):** Exports a Java-built [`NavGrid`](../../api-reference/packages/yapl-core-nav.md) back out to a `navgrid.json` file.

{% stepper %}
{% step %}
### Place `navgrid.json` in `src/main/deploy/`

Put your field's `navgrid.json` inside `src/main/deploy/yapl/navgrid.json` (or `src/main/deploy/yapl/navgrid.json`).

**Check it:** Confirm the file contains `field_size` (`x`, `y` in meters), `nodeSizeMeters`, and the `grid` 2D boolean array.
{% endstep %}

{% step %}
### Load the grid at robot startup

Load the file once during initialization in `first.robot` (never inside your 20 ms periodic loop):

```java
package first.robot;

import java.io.IOException;
import java.nio.file.Path;
import org.wpilib.system.Filesystem;
import yapl.core.nav.NavGrid;
import yapl.core.nav.NavGridJsonLoader;

public final class FieldNavGridLoader {
  private FieldNavGridLoader() {}

  public static NavGrid loadFromDeploy() {
    Path navgridPath =
        Filesystem.getDeployDirectory().toPath().resolve("yapl/navgrid.json");
    try {
      return NavGridJsonLoader.fromPath(navgridPath);
    } catch (IOException e) {
      throw new IllegalStateException("Failed to load NavGrid from " + navgridPath, e);
    }
  }
}
```

**Check it:** Log `navGrid.getCols()`, `navGrid.getRows()`, and `navGrid.getCellSizeMeters()` at startup and verify they match your field dimensions (`16.54 m x 8.07 m`).
{% endstep %}

{% step %}
### Optional: Export a Java-built `NavGrid` back to JSON

If you define obstacles in Java via `navGrid.addStaticRect(...)` and want external path generators's GUI to share the exact same map, export it with [`external path generatorsConfigSync.exportNavGridJson(navGrid)`](../../api-reference/packages/yapl-core-config.md):

```java
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import yapl.core.config.external path generatorsConfigSync;

String json = external path generatorsConfigSync.exportNavGridJson(navGrid);
Files.writeString(
    Path.of("src/main/deploy/yapl/navgrid.json"), json, StandardCharsets.UTF_8);
```

**Check it:** Open the exported file in external path generators or reload it with [`NavGridJsonLoader.fromPath(...)`](../../api-reference/packages/yapl-core-nav.md) and confirm blocked cell counts match identically.
{% endstep %}
{% endstepper %}

## Troubleshooting

| Symptom | Likely Cause | Fix |
| --- | --- | --- |
| `NoSuchFileException` on SystemCore | `navgrid.json` was placed outside `src/main/deploy/` | Move the file into `src/main/deploy/yapl/navgrid.json` and redeploy. |
| Robot clips corners of field structures | `navgrid.json` was not inflated by the robot's half-diagonal bumper radius | Inflate obstacles by at least `hypot(length/2, width/2) + 0.05 m` (see [Alliance Flipping & NavGrid Inflation](../understanding/alliance-flipping-and-inflation.md)). |
| Pathfinding feels sluggish | `nodeSizeMeters` is overly fine (for example `0.02 m`) | Use `0.10 m` to `0.20 m` cells for sub-500 us [`BitSetThetaStarPathfinder`](../../api-reference/packages/yapl-core-nav.md) queries. |

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
