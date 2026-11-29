# `yapl.core.nav`

Public API types in `yapl.core.nav` (5 types).

## `BitSetThetaStarPathfinder` (`class`)

Any-angle Theta* pathfinder backed by reusable primitive arrays over a flat `NavGrid`. Thread safety: instances are single-threaded and must not be called concurrently with each other or with concurrent mutations to the backing `NavGrid`.

**Key constructors and methods:**

- `BitSetThetaStarPathfinder(NavGrid grid)`
- `void warmup()`
- `Optional<List<Translation2d>> findPath(Translation2d start, Translation2d goal)`

## `BoundedPathCache` (`class`)

FRC 254-inspired bounded LRU pathfinder query cache (default 120 entries, 0.8 m tolerance) with automatic obstacle-epoch invalidation.

**Key constructors and methods:**

- `BoundedPathCache()`
- `BoundedPathCache(int maxEntries, double toleranceMeters)`
- `void setObstacleEpoch(long epoch)`
- `Optional<List<Translation2d>> lookup( Translation2d start, Translation2d goal, long obstacleEpoch)`
- `void put( Translation2d start, Translation2d goal, List<Translation2d> path, long obstacleEpoch)`
- `int size()`
- `void clear()`

## `NavGrid` (`class`)

Compact flat-BitSet 2D occupancy grid with static field obstacles and fast dynamic circle stamping.

**Key constructors and methods:**

- `NavGrid(double fieldLengthMeters, double fieldWidthMeters, double cellSizeMeters)`
- `void setStaticCell(int col, int row, boolean blocked)`
- `void addStaticRect( double minX, double minY, double maxX, double maxY, double inflationMeters)`
- `void clearDynamicObstacles()`
- `void addDynamicCircle(Translation2d center, double radiusMeters)`
- `boolean isStaticBlocked(int col, int row)`
- `boolean isBlocked(int col, int row)`
- `int worldToCol(double x)`
- `int worldToRow(double y)`
- `int clampCol(int col)`
- `int clampRow(int row)`
- `double colToWorldX(int col)`
- `double rowToWorldY(int row)`
- `int getCols()`
- `int getRows()`
- `double getCellSizeMeters()`
- `double getFieldLengthMeters()`
- `double getFieldWidthMeters()`

## `NavGridJsonLoader` (`class`)

Zero-dependency JSON loader for `NavGrid` supporting both PathPlanner `navgrid.json` boolean matrices and YACS `onshape-field-exporter` rectangular obstacle lists.

**Key constructors and methods:**

- `NavGrid fromPath(Path path)`
- `NavGrid fromString(String json)`

## `Pathfinder` (`interface`)

Pluggable global obstacle pathfinder SPI (BitSet Theta*, PathPlanner LocalADStar, etc.).
