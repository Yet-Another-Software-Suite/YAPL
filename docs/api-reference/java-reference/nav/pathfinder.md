# Pathfinder

**Package:** `yapl.core.nav`\
**Javadoc:** [`Pathfinder`](https://javadocs.yassrobotics.com/yapl/yapl/core/nav/Pathfinder.html)

Minimal interface implemented by grid and graph pathfinders consumed by [MotionController](../core/motion-controller.md).

```java
import yapl.core.nav.Pathfinder;
```

## Methods

* **`findPath(Translation2d start, Translation2d goal)`** - Returns: `Optional<List<Translation2d>>`; Description: Computes a waypoint polyline from `start` to `goal`, or empty if unreachable
* **`warmup()`** - Returns: `void`; Description: Optional JIT pre-warming hook called before autonomous (default no-op)
