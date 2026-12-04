# BitSetThetaStarPathfinder

**Package:** `yapl.core.nav`\
**Implements:** [Pathfinder](pathfinder.md)\
**Javadoc:** [`BitSetThetaStarPathfinder`](https://javadocs.yassrobotics.com/yapl/yapl/core/nav/BitSetThetaStarPathfinder.html)

Any-angle Theta* pathfinder backed by primitive arrays and BitSets for sub-millisecond replanning with minimal garbage collection. Uses Bresenham line-of-sight checks to produce short, smooth polylines instead of jagged 8-connected zigzags.

```java
import yapl.core.nav.BitSetThetaStarPathfinder;
```

## Constructor

```java
public BitSetThetaStarPathfinder(NavGrid grid)
```

## Methods

* **`warmup()`** - Returns: `void`; Description: Runs dummy searches to warm up JVM JIT compilation
* **`findPath(Translation2d start, Translation2d goal)`** - Returns: `Optional<List<Translation2d>>`; Description: Plans a path respecting both static and dynamic obstacles
* **`findPathStaticOnly(Translation2d start, Translation2d goal)`** - Returns: `Optional<List<Translation2d>>`; Description: Plans a path using only static field obstacles
* **`findPathWithStaticFallback(Translation2d start, Translation2d goal, double maxDetourOverheadMeters)`** - Returns: `Optional<List<Translation2d>>`; Description: Uses dynamic path unless blocked or longer than static path + overhead
* **`polylineLength(List<Translation2d> waypoints)`** - Returns: `double`; Description: Static utility returning total Euclidean path length in meters
