# TelemetryVerbosity

**Package:** `yapl.core.telemetry`\
**Javadoc:** [`TelemetryVerbosity`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/telemetry/TelemetryVerbosity.html)

How much YAPL publishes while your robot runs. The full list of keys is in [Telemetry keys](../../../documentation/reference/configuration-and-telemetry.md#telemetry-keys).

```java
import yapl.core.telemetry.TelemetryVerbosity;
```

## Values

* **`LOW`**: state, goal pose, distance to goal, and cross-track error. The [PathingTelemetry](pathing-telemetry.md) constructors use this if you don't choose one.
* **`MID`**: adds the current pose, commanded velocities, and replan counts.
* **`HIGH`**: adds `Tuning/` entries that change most `MotionConstraints` while a path runs. Use it in the shop, not in matches.
