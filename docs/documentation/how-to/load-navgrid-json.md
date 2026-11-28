---
icon: file-code
---

# How do I load a field NavGrid from JSON?

**Goal:** Keep your field obstacles in `src/main/deploy/yapl/navgrid.json` so you can tweak clearances between matches without recompiling Java code.

**Before you start:** Make sure you have completed [Step 2: Build the NavGrid & Controller](../tutorials/first-auto-path/step-2-controller-and-navgrid.md).

{% stepper %}
{% step %}
### Create `src/main/deploy/yapl/navgrid.json`

```json
{
  "fieldLengthMeters": 16.54,
  "fieldWidthMeters": 8.21,
  "cellSizeMeters": 0.20,
  "defaultInflationMeters": 0.55,
  "staticRects": [
    { "name": "CenterStage", "minX": 4.0, "minY": 3.2, "maxX": 5.2, "maxY": 5.0 },
    { "name": "FarBarrier",  "minX": 11.3, "minY": 3.2, "maxX": 12.5, "maxY": 5.0 }
  ]
}
```
{% endstep %}

{% step %}
### Load it with `NavGridJsonLoader`

```java
import java.nio.file.Path;
import org.wpilib.system.Filesystem;
import yapl.core.nav.NavGrid;
import yapl.core.nav.NavGridJsonLoader;

Path gridPath = Filesystem.getDeployDirectory().toPath().resolve("yapl/navgrid.json");
NavGrid grid = NavGridJsonLoader.fromPath(gridPath);
```
{% endstep %}
{% endstepper %}

{% hint style="tip" %}
You can also load inline JSON strings in JUnit 5 unit tests using `NavGridJsonLoader.fromString(jsonText)`, zero filesystem setup required!
{% endhint %}
