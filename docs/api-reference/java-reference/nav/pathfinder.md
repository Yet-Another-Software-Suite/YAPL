# Pathfinder

**Package:** `yapl.core.nav`\
**Javadoc:** [`Pathfinder`](https://javadocs.yassrobotics.com/yapl/yapl/core/nav/Pathfinder.html)

Minimal interface implemented by grid and graph pathfinders consumed by [MotionController](../core/motion-controller.md).

```java
import yapl.core.nav.Pathfinder;
```

## Methods

| Method | Returns | Description |
| --- | --- | --- |
| `findPath(Translation2d start, Translation2d goal)` | `Optional<List<Translation2d>>` | Computes a waypoint polyline from `start` to `goal`, or empty if unreachable |
| `warmup()` | `void` | Optional JIT pre-warming hook called before autonomous (default no-op) |
