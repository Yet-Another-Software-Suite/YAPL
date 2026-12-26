# Pathfinder

**Package:** `yapl.core.nav`\
**Javadoc:** [`Pathfinder`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/nav/Pathfinder.html)

Minimal interface implemented by grid and graph pathfinders consumed by [MotionController](../core/motion-controller.md).

```java
import yapl.core.nav.Pathfinder;
```

## Methods

* **`findPath(Translation2d start, Translation2d goal)`** (`Optional<List<Translation2d>>`): Computes a waypoint polyline from `start` to `goal`, or empty if unreachable.
* **`warmup()`** (`void`): Optional. Called at startup to make the first plan quicker. Does nothing by default.
