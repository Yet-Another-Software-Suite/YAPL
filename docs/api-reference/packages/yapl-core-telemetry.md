# `yapl.core.telemetry`

Built-in **NT4** (NetworkTables 4) and WPILib **DataLog** (`.wpilog`) telemetry publisher for AdvantageScope. See [Step 4: Simulate & View in AdvantageScope](../../documentation/tutorials/first-auto-path/step-4-simulate-and-advantagescope.md).

## `PathingTelemetry`

Implements `AutoCloseable`:

* `PathingTelemetry(String tableName)`: Publishes to NT4 under `tableName` (for example `"YAPL"`).
* `PathingTelemetry(String tableName, DataLog dataLog)`: Publishes to both NT4 and a WPILib `DataLog` file.
* `publish(...)`: Logs current `Pose2d`, active goal `Pose2d`, `MotionState`, and cross-track error (`m`).
* `close()`: Releases all NT4 publishers cleanly.

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `AutoPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
