# FieldCoordinateSystem

**Package:** `yapl.core`\
**Javadoc:** [`FieldCoordinateSystem`](https://javadocs.yassrobotics.com/yapl/yapl/core/FieldCoordinateSystem.html)

Enum representing the field coordinate frame used by [NavGrid](../nav/nav-grid.md) and path transforms. Supports both legacy 2023-2026 `BLUE_WALL` and WPILib 2027 SystemCore `CENTER_RED`.

```java
import yapl.core.FieldCoordinateSystem;
```

## Values

* **`BLUE_WALL`**: origin at the right corner of the Blue alliance wall; `+X` points toward Red, `+Y` points left.
* **`CENTER_RED`**: origin at field center; `+X` points away from the Red alliance wall toward Blue.

## Conversion methods

| Method | Returns | Description |
| --- | --- | --- |
| `blueWallToCenterRed(Translation2d pt, double lengthM, double widthM)` | `Translation2d` | Converts a `BLUE_WALL` translation to `CENTER_RED` |
| `centerRedToBlueWall(Translation2d pt, double lengthM, double widthM)` | `Translation2d` | Converts a `CENTER_RED` translation to `BLUE_WALL` |
| `blueWallToCenterRed(Pose2d pose, double lengthM, double widthM)` | `Pose2d` | Converts a `BLUE_WALL` pose to `CENTER_RED` |
| `centerRedToBlueWall(Pose2d pose, double lengthM, double widthM)` | `Pose2d` | Converts a `CENTER_RED` pose to `BLUE_WALL` |
| `rotateFieldVelocities180(ChassisVelocities velocities)` | `ChassisVelocities` | Negates `vx` and `vy` while keeping `omega` |

## Instance methods

| Method | Returns | Description |
| --- | --- | --- |
| `flipTranslation(Translation2d pt, double lengthM, double widthM, FlipMode mode)` | `Translation2d` | Flips a translation in this coordinate system |
| `flipRotation(Rotation2d rot, FlipMode mode)` | `Rotation2d` | Flips a heading in this coordinate system |
| `flipPose(Pose2d pose, double lengthM, double widthM, FlipMode mode)` | `Pose2d` | Flips a pose in this coordinate system |
| `minX(double fieldLengthMeters)` | `double` | Minimum valid X coordinate (`0.0` or `-length / 2`) |
| `minY(double fieldWidthMeters)` | `double` | Minimum valid Y coordinate (`0.0` or `-width / 2`) |
