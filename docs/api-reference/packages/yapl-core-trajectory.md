# `yapl.core.trajectory`

Zero-dependency adapter layer allowing [`YaplMotionController`](yapl-core.md) to follow Choreo, PathPlanner, BLine, or custom waypoint trajectories without pulling external JARs into `yapl-core`. See [How do I use PathPlanner, BLine, or Choreo with YAPL?](../../documentation/how-to/adapt-choreo-and-pathplanner.md).

## `TrajectorySample`

Immutable record holding sample timestamp (`s`), target field `Pose2d`, and feedforward `ChassisVelocities`.

## `TrajectorySource`

Minimal interface (`sampleAt(double timestampSeconds, boolean flipForRed)` and `totalTimeSeconds()`) implemented by all external trajectory adapters.

## `ExternalTrajectoryAdapters`

* `fromChoreoSampler(double totalTimeSeconds, ...)`: Wraps Choreo's `sampleAt(timeSec, flipForRed)` into a `TrajectorySource`.
* `fromBlueOriginSampler(double totalTimeSeconds, AllianceFlipper flipper, ...)`: Wraps any Blue-only sampler and flips both pose and velocities for Red automatically.
* `fromPolylineWaypoints(List<Pose2d> blueWaypoints, double cruiseSpeedMps)`: Converts a BLine-style waypoint list into a smooth `TrajectorySource`.
