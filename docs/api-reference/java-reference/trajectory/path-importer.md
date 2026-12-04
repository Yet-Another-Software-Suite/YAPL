# PathImporter

**Package:** `yapl.core.trajectory`\
**Javadoc:** [`PathImporter`](https://javadocs.yassrobotics.com/yapl/yapl/core/trajectory/PathImporter.html)

Auto-detecting path importer for **PathPlanner** (`.path`), **Choreo** (`.traj`), **BLine**, and **YAPL Studio** JSON files. Also builds [AutoPath](auto-path.md) instances from raw waypoint lists or wraps external blue-origin samplers.

```java
import yapl.core.trajectory.PathImporter;
```

## Methods

* **`importPath(Path jsonFile)`** - Returns: `AutoPath`; Description: Loads and auto-detects a path JSON file (`DEFAULT_CRUISE_SPEED_MPS = 3.5`)
* **`importPath(Path jsonFile, double defaultCruiseSpeedMps)`** - Returns: `AutoPath`; Description: Loads a path JSON file with a custom cruise speed fallback
* **`importPathJson(String json, String fallbackName)`** - Returns: `AutoPath`; Description: Parses raw JSON text using default cruise speed
* **`importPathJson(String json, String fallbackName, double defaultCruiseSpeedMps)`** - Returns: `AutoPath`; Description: Parses raw JSON text with a custom cruise speed
* **`fromWaypoints(String name, List<Pose2d> waypoints, double cruiseSpeedMps)`** - Returns: `AutoPath`; Description: Builds an `AutoPath` directly from waypoints
* **`fromWaypoints(String name, List<Pose2d> waypoints, double cruiseSpeedMps, List<PathEvent> events)`** - Returns: `AutoPath`; Description: Builds an `AutoPath` with attached `PathEvent` triggers
* **`fromBlueOriginSampler(DoubleFunction<Optional<TrajectorySample>> sampler, double totalTimeSeconds, AllianceFlipper flipper)`** - Returns: `TrajectorySource`; Description: Adapts any external blue-origin sampler with automatic red flipping

## Example

```java
Path file = Filesystem.getDeployDirectory().toPath().resolve("choreo/ScoreTwo.traj");
AutoPath path = PathImporter.importPath(file);
```
