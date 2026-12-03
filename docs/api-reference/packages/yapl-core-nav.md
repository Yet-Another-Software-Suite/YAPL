# `yapl.core.nav`

Flat-`BitSet` occupancy grids, any-angle Theta* pathfinding, bounded caching, and stateful dynamic path following (`yapl-core`).

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL currently supports both the legacy 2023-2026 `BLUE_WALL` coordinate system (for 2026 REBUILT testing) and the WPILib 2027 SystemCore `CENTER_RED` standard via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## `NavGrid`

Compact 2D occupancy grid supporting static obstacle inflation, narrow-gap sealing, walkable snapping, and fast dynamic circle stamping.

* `NavGrid(double fieldLengthMeters, double fieldWidthMeters, double cellSizeMeters)`: Legacy `BLUE_WALL` constructor covering `[0, L] x [0, W]`.
* `NavGrid(double fieldLengthMeters, double fieldWidthMeters, double cellSizeMeters, FieldCoordinateSystem coordinateSystem)`: Coordinate-aware constructor supporting `CENTER_RED` (`[-L/2, +L/2] x [-W/2, +W/2]`) and `BLUE_WALL`.
* `addStaticRect(minX, minY, maxX, maxY, inflationMeters)`: Stamps an inflated static obstacle rectangle.
* `sealNarrowGaps(double minRobotWidthMeters)`: Seals impassable pockets narrower than your robot.
* `addDynamicCircle(Translation2d center, double radiusMeters)` / `clearDynamicObstacles()`: Stamps live opponent circles each tick.
* `snapToNearestWalkable(Translation2d point)`: Returns `Optional<Translation2d>` snapped to the nearest free cell.

## `BitSetThetaStarPathfinder`

Any-angle Theta* pathfinder with line-of-sight smoothing over `NavGrid`.

## `DynamicPathFollower` & `DynamicPathFollowerConfig`

Stateful high-level follower combining `NavGrid`, `BitSetThetaStarPathfinder`, `DynamicAvoidanceConfig`, and `AttcCbfSafetyFilter` with smooth goal deceleration, corridor-bypass hysteresis, and anti-stall recovery.

## `NavGridJsonLoader`

Loads `deploy/yapl/navgrid.json` into a `NavGrid` with configurable robot bumper inflation.

## `BoundedPathCache`

Bounded LRU cache that avoids redundant Theta* solves when start and goal poses stay within tolerance.
