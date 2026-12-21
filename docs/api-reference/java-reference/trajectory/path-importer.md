# PathImporter

**Package:** `yapl.core.trajectory`\
**Javadoc:** [`PathImporter`](https://javadocs.yassrobotics.com/yapl/yapl/core/trajectory/PathImporter.html)

Auto-detecting path importer for **PathPlanner** (`.path`), **BLine** (2027 `path_elements` JSON), **Choreo** (`.traj`), and **YAPL Studio** JSON files. It also builds [AutoPath](auto-path.md) instances from waypoint lists or wraps external blue-origin samplers.

```java
import yapl.core.trajectory.PathImporter;
```

## Methods

* **`importPath(Path jsonFile)`** (`AutoPath`): Loads and auto-detects a PathPlanner, BLine, Choreo, or YAPL Studio JSON file (`DEFAULT_CRUISE_SPEED_MPS = 3.5`).
* **`importPath(Path jsonFile, double defaultCruiseSpeedMps)`** (`AutoPath`): Loads and auto-detects a path JSON file using a custom fallback cruise speed.
* **`importPathJson(String json, String fallbackName)`** (`AutoPath`): Parses raw JSON text using the default `3.5 m/s` fallback cruise speed.
* **`importPathJson(String json, String fallbackName, double defaultCruiseSpeedMps)`** (`AutoPath`): Parses raw JSON text with a custom fallback cruise speed.
* **`fromBLineJson(String json, String fallbackName)`** (`AutoPath`): Parses BLine-Lib 2027 `path_elements[]` JSON (`translation`, `waypoint`, `rotation`, `event_trigger`, and `constraints.max_velocity_meters_per_sec`) using the default cruise speed fallback.
* **`fromBLineJson(String json, String fallbackName, double defaultCruiseSpeedMps)`** (`AutoPath`): Parses BLine-Lib 2027 `path_elements[]` JSON with a custom fallback cruise speed.
* **`fromWaypoints(String name, List<Pose2d> waypoints, double cruiseSpeedMps)`** (`AutoPath`): Builds an `AutoPath` directly from waypoints.
* **`fromWaypoints(String name, List<Pose2d> waypoints, double cruiseSpeedMps, List<PathEvent> events)`** (`AutoPath`): Builds an `AutoPath` with attached [`PathEvent`](../events/path-event.md) triggers.
* **`fromBlueOriginSampler(DoubleFunction<Optional<TrajectorySample>> sampler, double totalTimeSeconds, AllianceFlipper flipper)`** (`TrajectorySource`): Adapts any external blue-origin time sampler with automatic red-alliance flipping.

## Example

```java
Path file = Filesystem.getDeployDirectory().toPath().resolve("autos/paths/ScoreTwo.json");
AutoPath path = PathImporter.importPath(file);
```
