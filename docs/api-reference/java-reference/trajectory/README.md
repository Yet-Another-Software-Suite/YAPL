# Trajectory

Path representations and importers for PathPlanner, Choreo, BLine, and YAPL Studio in `yapl.core.trajectory`.

* [AutoPath](auto-path.md): immutable path carrying waypoints, dense samples, events, and alliance flipping.
* [PathImporter](path-importer.md): auto-detecting JSON importer for PathPlanner, Choreo, BLine, and YAPL Studio files.
* [TrajectorySource](trajectory-source.md): minimal time-indexed trajectory interface consumed by `MotionController`.
* [TrajectorySample](trajectory-sample.md): immutable timestamped pose and field-relative velocity sample.
