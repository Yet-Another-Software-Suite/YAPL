# PathingTelemetry

**Package:** `yapl.core.telemetry`\
**Implements:** `AutoCloseable`\
**Javadoc:** [`PathingTelemetry`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/telemetry/PathingTelemetry.html)

Publishes AdvantageScope-ready NetworkTables 4 (NT4) and optional WPILib `DataLog` signals for [MotionController](../core/motion-controller.md) and [DynamicPathFollower](../nav/dynamic-path-follower.md). At `TelemetryVerbosity.HIGH`, it also exposes a `Tuning/` subtable so you can live-tune [MotionConstraints](../core/motion-constraints.md) from Glass or AdvantageScope.

```java
import yapl.core.telemetry.PathingTelemetry;
import yapl.core.telemetry.TelemetryVerbosity;
```

## Constructors

```java
public PathingTelemetry(String tableName)
public PathingTelemetry(String tableName, DataLog dataLog)
public PathingTelemetry(String tableName, TelemetryVerbosity verbosity)
public PathingTelemetry(String tableName, TelemetryVerbosity verbosity, DataLog dataLog)
```

In most robot code you do not construct `PathingTelemetry` directly; attach it with `controller.withTelemetry("YAPL", TelemetryVerbosity.MID)` and call `controller.updateTelemetry()` in `robotPeriodic()`.

## Methods

* **`getVerbosity()`** (`TelemetryVerbosity`): Active verbosity tier (`LOW`, `MID`, or `HIGH`).
* **`seedTuningEntries(MotionConstraints constraints)`** (`void`): Seeds `Tuning/` NT4 entries at `HIGH` verbosity.
* **`applyTuningOverrides(MotionConstraints requested)`** (`MotionConstraints`): The limits a new path uses: `requested`, except any `Tuning/` value someone changed, which is kept. Returns `requested` below `HIGH`.
* **`pollLiveTunedConstraints(MotionConstraints current)`** (`MotionConstraints`): Reads `Tuning/` overrides at `HIGH`; returns `current` unchanged at `LOW`/`MID`.
* **`publish(...)` / `publishSnapshot(...)`** (`void`): Publishes the state, poses, velocities, distances and replan counts allowed by the verbosity.
* **`close()`** (`void`): Closes NT4 publishers and releases resources.
