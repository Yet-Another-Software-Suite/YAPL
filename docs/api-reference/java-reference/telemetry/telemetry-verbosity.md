# TelemetryVerbosity

**Package:** `yapl.core.telemetry`\
**Javadoc:** [`TelemetryVerbosity`](https://javadocs.yassrobotics.com/yapl/yapl/core/telemetry/TelemetryVerbosity.html)

Three-tier telemetry verbosity enum matching YAMS conventions.

```java
import yapl.core.telemetry.TelemetryVerbosity;
```

## Values

* **`LOW`**: essential state, goal pose, distance to goal, and finished flag. Recommended for competition matches.
* **`MID`**: adds active waypoint polyline, cross-track error, and commanded chassis velocities. Recommended for practice and AdvantageScope replay.
* **`HIGH`**: adds full diagnostics plus live-tunable `Tuning/` NetworkTables entries for `MotionConstraints`. Recommended for shop tuning only.
