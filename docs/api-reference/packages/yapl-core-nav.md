# `yapl.core.nav`

Flat-`BitSet` occupancy grids, any-angle Theta* pathfinding, bounded caching, and stateful dynamic path following (`yapl-core`).

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL supports legacy `BLUE_WALL` (2026 REBUILT testing) alongside WPILib 2027 SystemCore `CENTER_RED` via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (`NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## `NavGrid`

Compact 2D occupancy grid supporting static obstacle inflation, narrow-gap sealing, walkable snapping, and fast dynamic circle stamping.

* `NavGrid(double fieldLengthMeters, double fieldWidthMeters, double cellSizeMeters)`: Legacy `BLUE_WALL` constructor covering `[0, L] x [0, W]`.
* `NavGrid(double fieldLengthMeters, double fieldWidthMeters, double cellSizeMeters, FieldCoordinateSystem coordinateSystem)`: Coordinate-aware constructor supporting `CENTER_RED` (`[-L/2, +L/2] x [-W/2, +W/2]`) and `BLUE_WALL`.
* `void addStaticRect(double minX, double minY, double maxX, double maxY, double inflationMeters)`: Stamps an inflated static obstacle rectangle.
* `int sealNarrowGaps(double minRobotWidthMeters)`: Seals impassable pockets narrower than your robot and returns the sealed cell count.
* `void addDynamicCircle(Translation2d center, double radiusMeters)` / `void clearDynamicObstacles()`: Stamps or clears live opponent circles each tick.
* `Optional<Translation2d> snapToNearestWalkable(Translation2d point)` / `snapToNearestWalkable(Translation2d point, boolean ignoreDynamic)`: Snaps a blocked point to the nearest free cell.
* `FieldCoordinateSystem getCoordinateSystem()` / `double getOriginXMeters()` / `double getOriginYMeters()`: Returns coordinate frame and grid origin offset.

## `BitSetThetaStarPathfinder`

Any-angle Theta* pathfinder with line-of-sight smoothing over `NavGrid` (`List<Translation2d> findPath(NavGrid grid, Translation2d start, Translation2d goal)`).

## `DynamicPathFollower` & `DynamicPathFollowerConfig`

Stateful high-level follower combining `NavGrid`, `BitSetThetaStarPathfinder`, `DynamicAvoidanceConfig`, and `AttcCbfSafetyFilter` (`ChassisVelocities computeVelocity(...)`). See [Configuration and Telemetry](../../documentation/reference/configuration-and-telemetry.md) for all config fields.

## `DynamicAvoidanceConfig`

Configuration record controlling dynamic replanning cooldown (`replanCooldownSec`), stuck detection (`stuckWindowSec`, `minProgressMeters`), and escape duration (`escapeDurationSec`).

## `DisabledRobotObstaclePromoter`

Promotes confirmed stalled robots into temporary dynamic obstacles stamped into `NavGrid` (`promote(id, position, radius)`, `demote(id)`, `stampIntoNavGrid(NavGrid)`).

## `NavGridJsonLoader`

Pure-Java JSON loader for `deploy/yapl/navgrid.json` (`NavGrid fromPath(Path)` and `NavGrid fromString(String)`).

## `BoundedPathCache`

Bounded LRU cache avoiding redundant Theta* solves when start and goal poses remain within tolerance.
