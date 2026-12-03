# `yapl.core.nav`

2D obstacle grids, BitSet Theta* any-angle pathfinding, LRU path caching, and live disabled-robot obstacle promotion. See [How do I load a field NavGrid from JSON?](../../documentation/how-to/load-navgrid-json.md).

## `NavGrid`

2D boolean occupancy grid separating permanent static walls from temporary dynamic obstacles:

* `NavGrid(double fieldLengthMeters, double fieldWidthMeters, double cellSizeMeters)`
* `setStaticCell(int col, int row, boolean blocked)` / `addStaticRect(...)`
* `clearDynamicObstacles()` / `addDynamicCircle(Translation2d center, double radiusMeters)`
* `isStaticBlocked(col, row)` / `isBlocked(col, row)`
* Coordinate helpers: `worldToCol(x)`, `worldToRow(y)`, `clampCol(col)`, `clampRow(row)`, `colToWorldX(col)`, `rowToWorldY(row)`
* Dimensions: `getCols()`, `getRows()`, `getCellSizeMeters()`, `getFieldLengthMeters()`, `getFieldWidthMeters()`.

## `NavGridJsonLoader`

* `NavGridJsonLoader.fromPath(Path path)` / `NavGridJsonLoader.fromString(String json)`: Zero-dependency JSON loader supporting external path generators and YAPL `navgrid.json` files.

## `Pathfinder` & `BitSetThetaStarPathfinder`

* `BitSetThetaStarPathfinder(NavGrid grid)` implementing `Pathfinder`.
* `warmup()`: Pre-warms JIT compilation at startup.
* `findPath(Translation2d start, Translation2d goal)`: Returns `Optional<List<Translation2d>>` using corner-safe Bresenham line-of-sight smoothing (checks both orthogonal cells on diagonal steps).

## `BoundedPathCache`

Access-order **LRU** (Least Recently Used) path cache (`DEFAULT_MAX_ENTRIES = 120`, `DEFAULT_TOLERANCE_METERS = 0.8`):

* `BoundedPathCache()` / `BoundedPathCache(int maxEntries, double toleranceMeters)`
* `setObstacleEpoch(long epoch)`: Invalidates stale entries whenever `NavGrid` obstacles change.
* `lookup(...)` / `put(...)` / `size()` / `clear()`.

## `DisabledRobotObstaclePromoter`

Promotes confirmed disabled/stalled robots into dynamic `NavGrid` obstacles:

* `DisabledRobotObstaclePromoter(double selfRadiusMeters, double safetyMarginMeters)`
* `promote(...)` / `demote(String robotId)` / `clear()`
* `stampIntoNavGrid(NavGrid navGrid)` / `promotedObstacles()`.

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
