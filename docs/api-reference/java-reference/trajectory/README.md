# Trajectory

Paths, the settings for running them, and the file importer, in `yapl.core.trajectory`.

* [AutoPath](auto-path.md): immutable path carrying waypoints, dense samples, events, and alliance flipping.
* [AutoPlanConfig](auto-plan-config.md): fluent execution settings, event callback, and end-of-path stop policy for `AutoPath`.
* [YaplAutoChooser](yapl-auto-chooser.md): deterministic autonomous routine chooser with default fallback, duplicate-name policies, and alliance mirroring.
* [PathImporter](path-importer.md): reads PathPlanner, BLine, Choreo and plain JSON files.
* [ChoreoTrajectory](choreo-trajectory.md): reads a Choreo `.traj` file into a WPILib `HolonomicTrajectory`, with accelerations and event times.
* [TrajectorySource](trajectory-source.md): minimal time-indexed trajectory interface consumed by `MotionController`.
* [TrajectorySample](trajectory-sample.md): immutable timestamped pose and field-relative velocity sample.
* [YaplPathConstraintValidator](yapl-path-constraint-validator.md): checks samples for timestamp order, finite values, speed and acceleration limits, and field bounds.
