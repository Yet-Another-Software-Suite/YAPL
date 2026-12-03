# WPILib 2027 Coordinate System

{% hint style="warning" %}
**Exclusive 2027 Cutover:** YAPL currently supports legacy `BLUE_WALL` natively so teams can test on 2026 REBUILT fields. Once the 2027 FRC game is released, **all of YAPL** (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 SystemCore **`CENTER_RED`** coordinate system exclusively.
{% endhint %}

## What changes in WPILib 2027

Starting with FRC 2027 and FTC 2027-2028 on SystemCore, FIRST is moving to a unified **Center/Red** field frame:

* **Origin `(0, 0, 0)`:** Exact center of the field on the floor surface (instead of the rightmost corner of the Blue alliance wall).
* **`+X` axis:** Points away from the Red alliance wall toward the Blue alliance wall.
* **`+Y` and `+Z` axes (NWU unchanged):** Standing behind the Red wall looking downfield (`+X`), `+Y` points left, `+Z` points up, `0 deg` aligns with `+X`, and counter-clockwise (CCW) rotation is positive.
* **Robot frame (unchanged):** `+X` forward, `+Y` left, `+Z` up, CCW positive.

## Coordinate system comparison

| Standard | Default Seasons | Origin `(0, 0)` | `+X` Direction |
| :--- | :--- | :--- | :--- |
| `CENTER_RED` | FRC 2027+, FTC 2027-2028+ | Field center | Away from Red wall |
| `BLUE_WALL` (legacy) | FRC 2023-2026 | Rightmost corner of Blue wall | Away from Blue wall |

## Why `CENTER_RED` simplifies alliance flipping

Because `(0, 0)` sits at the center of the field, flipping poses to the opposing alliance no longer depends on field length `L` or width `W`:

* **180-degree rotational symmetry:** `(x, y, theta)` becomes `(-x, -y, theta + pi)`.
* **Mirror-X symmetry:** `(x, y, theta)` becomes `(-x, y, pi - theta)`.

## Converting between legacy `BLUE_WALL` and `CENTER_RED`

For a field of length `L` and width `W`, `FieldCoordinateSystem` provides exact round-trip conversions (`x_c = L/2 - x_b`, `y_c = W/2 - y_b`, `theta_c = theta_b + pi`):

```java
import org.wpilib.math.geometry.Pose2d;
import yapl.core.FieldCoordinateSystem;
import yapl.core.nav.NavGrid;

// WPILib 2027 Center/Red grid covering [-L/2, +L/2] x [-W/2, +W/2]
NavGrid grid2027 = new NavGrid(16.54, 8.21, 0.20, FieldCoordinateSystem.CENTER_RED);

// Legacy 2026 Blue-Wall grid covering [0, L] x [0, W] (for 2026 REBUILT testing)
NavGrid legacyGrid = new NavGrid(16.54, 8.21, 0.20);

// Convert a legacy Blue-Wall pose into 2027 Center/Red
Pose2d centerRedPose = FieldCoordinateSystem.blueWallToCenterRed(legacyPose, 16.54, 8.21);
```
