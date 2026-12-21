# Trajectory

Path representations, execution settings, and JSON importers for PathPlanner, BLine, Choreo, and YAPL Studio in `yapl.core.trajectory`.

* [AutoPath](auto-path.md): immutable path carrying waypoints, dense samples, events, and alliance flipping.
* [AutoPlanConfig](auto-plan-config.md): fluent execution settings, event callback, and end-of-path stop policy for `AutoPath`.
* [PathImporter](path-importer.md): auto-detecting JSON importer for PathPlanner, BLine, Choreo, and YAPL Studio files.
* [TrajectorySource](trajectory-source.md): minimal time-indexed trajectory interface consumed by `MotionController`.
* [TrajectorySample](trajectory-sample.md): immutable timestamped pose and field-relative velocity sample.
