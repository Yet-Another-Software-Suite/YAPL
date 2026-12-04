# Load a Field NavGrid from JSON

A [`NavGrid`](../../api-reference/java-reference/nav/README.md) is a 2D occupancy grid of static field walls and structures, inflated outward by your robot's bumper radius so YAPL's pathfinder never plans a path through a wall. Loading it from `src/main/deploy/yapl/navgrid.json` lets you update field obstacles without recompiling Java.

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL currently supports both the legacy 2023-2026 `BLUE_WALL` coordinate system (for 2026 REBUILT testing) and the WPILib 2027 SystemCore `CENTER_RED` standard via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `AutoPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## Key terms

* **[`NavGrid`](../../api-reference/java-reference/nav/README.md):** 2D boolean grid (`cols x rows`) separating permanent static walls from temporary dynamic obstacles.
* **[`NavGridJsonLoader`](../../api-reference/java-reference/nav/README.md):** Pure-Java parser that reads `navgrid.json` with zero third-party JSON dependencies.
* **Deploy directory (`Filesystem.getDeployDirectory()`):** Folder WPILib copies onto **SystemCore** (or reads locally during desktop simulation).

{% stepper %}
{% step %}
### Export or place `navgrid.json` in `deploy/yapl/`

Export `navgrid.json` directly from [YAPL Studio](use-yapl-studio.md) or save your obstacle map at `src/main/deploy/yapl/navgrid.json`.

**Check it:** Confirm the JSON includes `field_size` (`x`, `y` in meters), `nodeSizeMeters`, and the `grid` 2D boolean array.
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

**Check it:** Log `navGrid.getCols()`, `navGrid.getRows()`, and `navGrid.getCellSizeMeters()` at startup and verify they match your field dimensions.
{% endstep %}
{% endstepper %}

## Troubleshooting

* **`NoSuchFileException` on SystemCore:** Move `navgrid.json` into `src/main/deploy/yapl/navgrid.json` and redeploy.
* **Robot clips corners of field structures:** Inflate static obstacles by at least `hypot(length / 2, width / 2) + 0.05 m` (see [Alliance Flipping & NavGrid Inflation](../understanding/alliance-flipping-and-inflation.md)).
* **Pathfinding feels sluggish:** Use `0.10 m` to `0.20 m` cells in `nodeSizeMeters` for sub-500 µs (microseconds) [`BitSetThetaStarPathfinder`](../../api-reference/java-reference/nav/README.md) queries.
