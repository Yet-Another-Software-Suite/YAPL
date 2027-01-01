# Telemetry

NetworkTables 4 (AdvantageScope), WPILib DataLog, and live-tuning support in `yapl.core.telemetry`.

* [PathingTelemetry](pathing-telemetry.md): NT4 and DataLog publisher with live constraint tuning at `HIGH` verbosity.
* [TelemetryVerbosity](telemetry-verbosity.md): `LOW`, `MID`, and `HIGH` verbosity tiers matching YAMS conventions.
* [TouchGoalSubscriber](touch-goal-subscriber.md): NT4 `/YAPL/TouchGoal/*` subscriber with monotonic sequence deduplication, field-bounds checks, and cancel priority.
