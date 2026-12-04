# BoundedPathCache

**Package:** `yapl.core.nav`\
**Javadoc:** [`BoundedPathCache`](https://javadocs.yassrobotics.com/yapl/yapl/core/nav/BoundedPathCache.html)

Epoch-aware LRU cache for storing planned polylines keyed by `(start, goal)` within a spatial tolerance. Automatically invalidates stale paths when the obstacle epoch changes.

```java
import yapl.core.nav.BoundedPathCache;
```

## Constructors

```java
public BoundedPathCache() // 120 entries, 0.8 m tolerance
public BoundedPathCache(int maxEntries, double toleranceMeters)
```

## Methods

| Method | Returns | Description |
| --- | --- | --- |
| `setObstacleEpoch(long epoch)` | `void` | Updates obstacle epoch; invalidates older entries |
| `lookup(Translation2d start, Translation2d goal)` | `Optional<List<Translation2d>>` | Returns a cached polyline if within tolerance and current epoch |
| `put(Translation2d start, Translation2d goal, List<Translation2d> path)` | `void` | Inserts a polyline under the current epoch |
| `size()` | `int` | Current number of cached entries |
| `clear()` | `void` | Empties the cache |
