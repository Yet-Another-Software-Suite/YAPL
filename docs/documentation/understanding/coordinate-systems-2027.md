# WPILib 2027 Field Coordinate System & Legacy Testing

> **2027 Transition Notice:** YAPL currently includes native support for both the legacy 2023-2026
> **`BLUE_WALL`** coordinate system (for 2026 REBUILT testing) and the new WPILib 2027 Systemcore
> **`CENTER_RED`** standard via [`FieldCoordinateSystem`](../../api-reference/packages/yapl-core.md).
> **Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`,
> `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 `CENTER_RED` coordinate
> system exclusively.**

## What is changing in WPILib 2027 (Systemcore)?

Starting with the 2027 FRC season (and FTC 2027-2028), FIRST and WPILib are moving to a unified
**Center/Red** field coordinate system across Systemcore tooling and AdvantageScope:

* **Origin `(0, 0, 0)`:** Moves from the rightmost corner of the Blue alliance wall to the **exact
  center of the field** on the floor surface.
* **`+X` axis:** Points **away from the Red alliance wall** (toward the Blue alliance wall).
* **`+Y` and `+Z` axes (NWU unchanged):** Standing behind the Red alliance wall looking downfield
  (`+X`), **`+Y` points to your left**, **`+Z` points up**, **`0 deg` aligns with `+X`**, and
  **counter-clockwise (CCW) rotation is positive**.
* **Robot-relative frame (unchanged):** `+X` forward, `+Y` left, `+Z` up, CCW positive.

## Legacy `BLUE_WALL` vs. 2027 `CENTER_RED`

* **`BLUE_WALL` (Legacy 2023-2026):** Origin at the rightmost corner of the Blue alliance wall;
  field bounds are `[0, L] x [0, W]`. Retained natively in YAPL only for legacy 2026 REBUILT
  simulation and testing.
* **`CENTER_RED` (WPILib 2027+ Exclusive Target):** Origin at field center; field bounds are
  `[-L/2, +L/2] x [-W/2, +W/2]`. Alliance flipping becomes independent of field dimensions:
  * **180-degree rotational symmetry:** `(x, y, theta) -> (-x, -y, theta + pi)`
  * **Mirror-X symmetry:** `(x, y, theta) -> (-x, y, pi - theta)`

## Converting Coordinates & Creating a 2027 `NavGrid`

```java
import org.wpilib.math.geometry.Pose2d;
import yapl.core.FieldCoordinateSystem;
import yapl.core.nav.NavGrid;

// 2027 Systemcore Center/Red grid covering [-L/2, +L/2] x [-W/2, +W/2]
NavGrid grid2027 = new NavGrid(16.54, 8.21, 0.20, FieldCoordinateSystem.CENTER_RED);

// Legacy 2026 Blue-Wall grid covering [0, L] x [0, W] (default until 2027 game release)
NavGrid legacy2026 = new NavGrid(16.54, 8.21, 0.20);

// Convert a legacy Blue-Wall pose into 2027 Center/Red
Pose2d centerRedPose = FieldCoordinateSystem.blueWallToCenterRed(legacyPose, 16.54, 8.21);
```
