# BitSetThetaStarPathfinder

**Package:** `yapl.core.nav`\
**Implements:** [Pathfinder](pathfinder.md)\
**Javadoc:** [`BitSetThetaStarPathfinder`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/nav/BitSetThetaStarPathfinder.html)

Any-angle Theta* pathfinder. It reuses its working arrays between searches. Uses Bresenham line-of-sight checks to produce a few straight lines instead of a zigzag.

```java
import yapl.core.nav.BitSetThetaStarPathfinder;
```

## Constructor

```java
public BitSetThetaStarPathfinder(NavGrid grid)
```

## Methods

* **`warmup()`** (`void`): Plans one path, so the first real plan is quicker.
* **`findPath(Translation2d start, Translation2d goal)`** (`Optional<List<Translation2d>>`): Plans a path respecting both static and dynamic obstacles.
* **`findPathStaticOnly(Translation2d start, Translation2d goal)`** (`Optional<List<Translation2d>>`): Plans a path using only static field obstacles.
* **`findPathWithStaticFallback(Translation2d start, Translation2d goal)`** (`Optional<List<Translation2d>>`): Goes around other robots, unless that is blocked or too long. Then it uses the static walls only.
* **`findPathWithStaticFallback(Translation2d start, Translation2d goal, DynamicAvoidanceConfig config)`** (`Optional<List<Translation2d>>`): The same, with the longest detour set by `config.maxDetourOverheadMeters()`.
* **`polylineLength(List<Translation2d> waypoints)`** (`double`): Static utility returning total Euclidean path length in meters.
