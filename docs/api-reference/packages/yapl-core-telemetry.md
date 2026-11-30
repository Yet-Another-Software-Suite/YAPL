# `yapl.core.telemetry`

Built-in **NT4** (NetworkTables 4) and WPILib **DataLog** (`.wpilog`) telemetry publisher for AdvantageScope. See [Step 4: Simulate & View in AdvantageScope](../../documentation/tutorials/first-auto-path/step-4-simulate-and-advantagescope.md).

## `YaplTelemetry`

Implements `AutoCloseable`:

* `YaplTelemetry(String tableName)`: Publishes to NT4 under `tableName` (for example `"YAPL"`).
* `YaplTelemetry(String tableName, DataLog dataLog)`: Publishes to both NT4 and a WPILib `DataLog` file.
* `publish(...)`: Logs current `Pose2d`, active goal `Pose2d`, `MotionState`, and cross-track error (`m`).
* `close()`: Releases all NT4 publishers cleanly.
