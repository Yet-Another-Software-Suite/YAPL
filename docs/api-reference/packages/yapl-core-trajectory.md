# `yapl.core.trajectory`

Zero-dependency standalone path and trajectory layer for [`YaplMotionController`](yapl-core.md).
See [How do I import exported paths into YAPL?](../../documentation/how-to/import-external-paths.md).

## `TrajectorySample`

Immutable record holding sample timestamp (`s`), target field `Pose2d`, and feedforward
`ChassisVelocities`.

## `TrajectorySource`

Minimal interface (`sampleAt(double timestampSeconds, boolean flipForRed)` and
`totalTimeSeconds()`) implemented by [`YaplPath`](#yaplpath) and custom trajectory sources.

## `YaplPath`

Immutable standalone path implementing `TrajectorySource` directly. Holds Blue-origin waypoints,
time-parameterized `TrajectorySample` points, and scheduled [`YaplPathEvent`](yapl-core-events.md)
triggers, with built-in Red-alliance flipping via `AllianceFlipper`.

## `YaplPathImporter`

* `importPath(Path jsonFile)` / `importPath(Path jsonFile, double defaultCruiseSpeedMps)`:
  Generic, source-agnostic JSON importer that auto-detects native YAPL Studio paths, sampled
  trajectories, anchor-waypoint files, and generic pose/point arrays.
* `importPathJson(String json, String fallbackName)`: Parses an in-memory JSON string into a
  `YaplPath`.
* `fromWaypoints(String name, List<Pose2d> blueWaypoints, double cruiseSpeedMps)`: Builds a smooth
  `YaplPath` directly from Blue-origin waypoints in Java.
* `fromBlueOriginSampler(double totalTimeSeconds, AllianceFlipper flipper, DoubleFunction<Optional<TrajectorySample>> blueSampler)`:
  Wraps any custom Blue-origin functional sampler with automatic Red-alliance pose and velocity
  flipping.
