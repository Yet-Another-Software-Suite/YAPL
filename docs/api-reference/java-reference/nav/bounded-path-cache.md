# BoundedPathCache

**Package:** `yapl.core.nav`\
**Javadoc:** [`BoundedPathCache`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/nav/BoundedPathCache.html)

Epoch-aware LRU cache for storing planned polylines keyed by `(start, goal)` within a spatial tolerance. The **epoch** is a number you raise each time the map changes, so older paths are ignored. Example: [Reuse planned paths](../../../documentation/how-to/coupled-accel-and-path-cache.md#reuse-planned-paths).

```java
import yapl.core.nav.BoundedPathCache;
```

## Constructors

```java
public BoundedPathCache() // 120 entries, 0.8 m tolerance
public BoundedPathCache(int maxEntries, double toleranceMeters)
```

## Methods

* **`setObstacleEpoch(long epoch)`** (`void`): Updates obstacle epoch; invalidates older entries.
* **`lookup(Translation2d start, Translation2d goal, long epoch)`** (`Optional<List<Translation2d>>`): Returns a saved path if both ends are within the tolerance and `epoch` matches.
* **`put(Translation2d start, Translation2d goal, List<Translation2d> path, long epoch)`** (`void`): Saves a path under `epoch`.
* **`size()`** (`int`): Current number of cached entries.
* **`clear()`** (`void`): Empties the cache.
