# NavGrid

**Package:** `yapl.core.nav`\
**Javadoc:** [`NavGrid`](https://javadocs.yassrobotics.com/yapl/yapl/core/nav/NavGrid.html)

BitSet-backed 2D occupancy grid separating permanent static field obstacles from per-tick dynamic obstacles. Supports both `BLUE_WALL` and `CENTER_RED` coordinate systems.

```java
import yapl.core.nav.NavGrid;
```

## Constructors

```java
public NavGrid(double fieldLengthMeters, double fieldWidthMeters, double cellSizeMeters)

public NavGrid(
    double fieldLengthMeters,
    double fieldWidthMeters,
    double cellSizeMeters,
    FieldCoordinateSystem coordinateSystem)
```

## Static obstacle setup

| Method | Returns | Description |
| --- | --- | --- |
| `setStaticCell(int col, int row, boolean blocked)` | `void` | Marks a single grid cell blocked or walkable |
| `addStaticRect(double minX, double minY, double maxX, double maxY, double inflationMeters)` | `void` | Stamps an inflated axis-aligned rectangle into the static layer |
| `sealNarrowGaps(double minRobotWidthMeters)` | `int` | Closes corridors narrower than `minRobotWidthMeters`; returns sealed cell count |

## Dynamic obstacle layer

| Method | Returns | Description |
| --- | --- | --- |
| `clearDynamicObstacles()` | `void` | Clears all dynamic obstacle cells without touching static obstacles |
| `addDynamicCircle(Translation2d center, double radiusMeters)` | `void` | Stamps a circular dynamic obstacle (such as another robot) |

## Queries and coordinate conversion

| Method | Returns | Description |
| --- | --- | --- |
| `isStaticBlocked(int col, int row)` | `boolean` | Checks only the static layer |
| `isBlocked(int col, int row)` | `boolean` | Checks static OR dynamic layers |
| `isBlocked(int col, int row, boolean ignoreDynamic)` | `boolean` | Checks static layer, optionally ignoring dynamic obstacles |
| `snapToNearestWalkable(Translation2d point)` | `Optional<Translation2d>` | Finds nearest walkable cell center (respects dynamic obstacles) |
| `snapToNearestWalkable(Translation2d point, boolean ignoreDynamic)` | `Optional<Translation2d>` | Finds nearest walkable cell center with optional dynamic ignore |
| `worldToCol(double x)` / `worldToRow(double y)` | `int` | Converts world meters to grid indices |
| `colToWorldX(int col)` / `rowToWorldY(int row)` | `double` | Converts grid indices to cell-center meters |
| `clampCol(int col)` / `clampRow(int row)` | `int` | Clamps indices to valid grid bounds |
| `getCols()` / `getRows()` / `getCellSizeMeters()` | `int` / `double` | Grid dimensions and resolution |
| `getFieldLengthMeters()` / `getFieldWidthMeters()` | `double` | Physical field size in meters |
| `getCoordinateSystem()` / `getOriginXMeters()` / `getOriginYMeters()` | `FieldCoordinateSystem` / `double` | Active coordinate system and grid origin |
