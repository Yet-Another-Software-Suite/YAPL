# `yapl.core.telemetry`

Public API types in `yapl.core.telemetry` (1 types).

## `YaplTelemetry` (`class`)

Publishes YAPL state, goal pose, distance, and cross-track error to NT4 for AdvantageScope, with optional WPILib `DataLog` struct logging for deterministic offline `.wpilog` replay.

**Key constructors and methods:**

- `YaplTelemetry(String tableName)`
- `YaplTelemetry(String tableName, DataLog dataLog)`
- `void publish( MotionState state, Pose2d goalPose, double distanceMeters, double crossTrackErrorMeters)`
- `void close()`
