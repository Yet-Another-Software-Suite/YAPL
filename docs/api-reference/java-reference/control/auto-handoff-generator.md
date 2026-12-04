# AutoHandoffGenerator

**Package:** `yapl.core.control`\
**Javadoc:** [`AutoHandoffGenerator`](https://javadocs.yassrobotics.com/yapl/yapl/core/control/AutoHandoffGenerator.html)

Computes safe corner handoff radii and corner speeds automatically from waypoint geometry and maximum lateral acceleration.

```java
import yapl.core.control.AutoHandoffGenerator;
import yapl.core.control.AutoHandoffGenerator.WaypointProfile;
```

## Methods

| Method | Returns | Description |
| --- | --- | --- |
| `generate(List<Translation2d> waypoints, double maxSpeedMps, double maxLateralAccelMps2)` | `List<WaypointProfile>` | Generates per-waypoint handoff radii (`>= 0.05 m`) and corner speeds |
