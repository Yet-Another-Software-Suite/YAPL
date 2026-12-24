---
icon: map
description: Load a map of the field's walls from navgrid.json at startup.
---

# How do I load a field NavGrid from JSON?

A [`NavGrid`](../../api-reference/java-reference/nav/nav-grid.md) is a map of the field, cut into small squares called cells. Each cell is open or blocked. Keeping it in a file lets you change the walls without touching your Java code.

You need a `navgrid.json` file. [YAPL Studio](use-yapl-studio.md) can export one.

{% stepper %}
{% step %}
### Put the file in your deploy folder

Save it as `src/main/deploy/yapl/navgrid.json`. WPILib copies the `deploy` folder to the robot along with your code.

**Check it:** the file has `field_size`, `nodeSizeMeters` and either `grid` or `obstacles`.
{% endstep %}

{% step %}
### Load it once at startup

```java
package first.robot;

import java.io.IOException;
import java.nio.file.Path;
import org.wpilib.system.Filesystem;
import yapl.core.nav.NavGrid;
import yapl.core.nav.NavGridJsonLoader;

public final class FieldNavGridLoader {
  private FieldNavGridLoader() {}

  /** Call once at startup. Reading a file takes too long for the robot loop. */
  public static NavGrid loadFromDeploy() {
    Path file = Filesystem.getDeployDirectory().toPath().resolve("yapl/navgrid.json");
    try {
      return NavGridJsonLoader.fromPath(file);
    } catch (IOException e) {
      throw new IllegalStateException("Could not read " + file, e);
    }
  }
}
```

Pass the result to your pathfinder: `new BitSetThetaStarPathfinder(FieldNavGridLoader.loadFromDeploy())`.

**Check it:** print `getCols()` and `getRows()` in simulation. A 16.541 m by 8.069 m field with 0.20 m cells gives 83 columns and 41 rows.
{% endstep %}
{% endstepper %}

## Write the file by hand

List the walls as rectangles, in meters from the center of the field. `+X` points toward the Blue wall:

```json
{
  "fieldCoordinateSystem": "CENTER_RED",
  "field_size": { "x": 16.541, "y": 8.069 },
  "nodeSizeMeters": 0.10,
  "obstacles": [
    { "minX": 3.3, "minY": -1.0, "maxX": 4.3, "maxY": 1.0, "inflationMeters": 0.62 }
  ]
}
```

`inflationMeters` makes the wall bigger by the size of your robot. See [why inflation matters](../understanding/alliance-flipping-and-inflation.md#why-walls-are-inflated).

## If it does not work

* **`NoSuchFileException`:** the file is not at `src/main/deploy/yapl/navgrid.json`. Move it, then deploy again.
* **The robot drives through walls:** the file has no `grid` or `obstacles`. YAPL loads it as an empty field, with no error.
* **The robot clips corners:** the inflation is too small. Use half your robot's diagonal, with bumpers, plus 0.05 m.
* **The state is `NO_PATH`:** the start or goal is inside a blocked cell, or a gap is too narrow for the inflated walls.

{% hint style="info" %}
A file without `fieldCoordinateSystem` is read as measured from the Blue corner, and converted. The map you get always uses the center origin. See [WPILib 2027 coordinate system](../understanding/coordinate-systems-2027.md).
{% endhint %}
