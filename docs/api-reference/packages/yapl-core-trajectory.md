# `yapl.core.trajectory`

Public API types in `yapl.core.trajectory` (3 types).

## `ExternalTrajectoryAdapters` (`class`)

Lightweight adapter factories for wrapping Choreo, PathPlanner, and BLine-style paths into `TrajectorySource` without adding compile/runtime JAR dependencies to `yapl-core`.

**Key constructors and methods:**

- `TrajectorySource fromChoreoSampler( double totalTimeSeconds, BiFunction<Double, Boolean, Optional<TrajectorySample>> ...`
- `TrajectorySource fromBlueOriginSampler( double totalTimeSeconds, AllianceFlipper flipper, DoubleFunction<Optional<Tra...`
- `TrajectorySource fromPolylineWaypoints( List<Translation2d> blueWaypoints, Rotation2d startHeading, Rotation2d endHea...`

## `TrajectorySample` (`record`)

Immutable field-relative trajectory sample at a specific timestamp.

## `TrajectorySource` (`interface`)

Library-agnostic trajectory source contract so YAPL can execute Choreo, PathPlanner, BLine, or custom trajectories without depending on third-party runtime JARs.
