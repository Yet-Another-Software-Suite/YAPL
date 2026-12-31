# PathImporter

**Package:** `yapl.core.trajectory`\
**Javadoc:** [`PathImporter`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/trajectory/PathImporter.html)

Path importer for **PathPlanner** (`.path`), **BLine** (2027 `path_elements` JSON), **Choreo** (`.traj`) and plain JSON files. It works out the format by itself. For a YAPL Studio file, it reads the waypoints' `xMeters` and `yMeters`, and takes the speed and acceleration from the **Robot & Grid** tab (`robotConfig.maxVel` and `maxAccel`). It also reads the events, and the top speed of each waypoint (`maxVelocityMps`). Between two waypoints, the lower speed counts. It also builds [AutoPath](auto-path.md) instances from waypoint lists or wraps your own Blue-alliance samplers.

```java
import yapl.core.trajectory.PathImporter;
```

Imported paths are always `CENTER_RED`. A file can name its own coordinate system in a top-level `fieldCoordinateSystem` field. A file without it is read as `BLUE_WALL`, and its poses, velocities and event positions are converted for a `16.541` by `8.069` meter field.

## Methods

* **`importPath(Path jsonFile)`** (`AutoPath`): Loads and auto-detects a PathPlanner, BLine, Choreo or plain JSON file (`DEFAULT_CRUISE_SPEED_MPS = 3.5`).
* **`importPath(Path jsonFile, double defaultCruiseSpeedMps)`** (`AutoPath`): Loads and auto-detects a path JSON file using a custom fallback cruise speed.
* **`importPath(Path jsonFile, double defaultCruiseSpeedMps, FieldCoordinateSystem fileSystem)`** (`AutoPath`): Same, for a file written in `fileSystem`. `CENTER_RED` files are not converted. Throws `IllegalArgumentException` if the file names a different system.
* **`importPathJson(String json, String fallbackName)`** (`AutoPath`): Parses raw JSON text using the default `3.5 m/s` fallback cruise speed.
* **`importPathJson(String json, String fallbackName, double defaultCruiseSpeedMps)`** (`AutoPath`): Parses raw JSON text with a custom fallback cruise speed.
* **`importPathJson(String json, String fallbackName, double defaultCruiseSpeedMps, FieldCoordinateSystem fileSystem)`** (`AutoPath`): Same, for JSON written in `fileSystem`.
* **`fromBLineJson(String json, String fallbackName)`** (`AutoPath`): Parses BLine-Lib 2027 `path_elements[]` JSON (`translation`, `waypoint`, `rotation`, `event_trigger`, and `constraints.max_velocity_meters_per_sec`) using the default cruise speed fallback.
* **`fromBLineJson(String json, String fallbackName, double defaultCruiseSpeedMps)`** (`AutoPath`): Parses BLine-Lib 2027 `path_elements[]` JSON with a custom fallback cruise speed.
* **`fromWaypoints(String name, List<Pose2d> waypoints, double cruiseSpeedMps)`** (`AutoPath`): Builds an `AutoPath` directly from `CENTER_RED` waypoints.
* **`fromWaypoints(String name, List<Pose2d> waypoints, double cruiseSpeedMps, List<PathEvent> events)`** (`AutoPath`): Builds an `AutoPath` with attached [`PathEvent`](../events/path-event.md) triggers.
* **`fromBlueOriginSampler(double totalTimeSeconds, AllianceFlipper flipper, DoubleFunction<Optional<TrajectorySample>> sampler)`** (`TrajectorySource`): Wraps your own Blue-alliance sampler, and flips it on Red. Samples are not converted: they must use the coordinate system of `flipper`, which is `CENTER_RED` by default.

## What it does not read

* **Choreo accelerations and splits.** Use [ChoreoTrajectory](choreo-trajectory.md) if you need them.
* **PathPlanner curves.** The control points are ignored, so curves become straight lines.
* **PathPlanner event marker positions, on paths with more than two waypoints.** PathPlanner counts in waypoints, so `0.9` is just before the second one. YAPL reads `0.9` as 90% of the whole path, and `1` or more as the end. These events run too late. On a two-waypoint path the position is roughly right. On longer paths, set the events in Java with [`withEvents`](auto-path.md).
* **The route YAPL Studio draws around obstacles.** The file only has your waypoints, and the robot drives straight between them.

## Example

```java
Path file = Filesystem.getDeployDirectory().toPath().resolve("autos/paths/ScoreTwo.json");
AutoPath path = PathImporter.importPath(file);
```
