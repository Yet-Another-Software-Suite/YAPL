# FieldCoordinateSystem

**Package:** `yapl.core`\
**Javadoc:** [`FieldCoordinateSystem`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/FieldCoordinateSystem.html)

Enum representing the field coordinate frame used by [NavGrid](../nav/nav-grid.md) and path transforms. `CENTER_RED`, the WPILib 2027 origin, is the default. `BLUE_WALL` is the 2023-2026 origin.

```java
import yapl.core.FieldCoordinateSystem;
```

## Values

* **`BLUE_WALL`**: origin at the right corner of the Blue alliance wall; `+X` points toward Red, `+Y` points left.
* **`CENTER_RED`**: origin at field center; `+X` points away from the Red alliance wall toward Blue.

## Conversion methods

* **`blueWallToCenterRed(Translation2d pt, double lengthM, double widthM)`** (`Translation2d`): Converts a `BLUE_WALL` translation to `CENTER_RED`.
* **`centerRedToBlueWall(Translation2d pt, double lengthM, double widthM)`** (`Translation2d`): Converts a `CENTER_RED` translation to `BLUE_WALL`.
* **`blueWallToCenterRed(Pose2d pose, double lengthM, double widthM)`** (`Pose2d`): Converts a `BLUE_WALL` pose to `CENTER_RED`.
* **`centerRedToBlueWall(Pose2d pose, double lengthM, double widthM)`** (`Pose2d`): Converts a `CENTER_RED` pose to `BLUE_WALL`.
* **`rotateFieldVelocities180(ChassisVelocities velocities)`** (`ChassisVelocities`): Negates `vx` and `vy` while keeping `omega`.

## File field

* **`JSON_KEY`** (`String`): `"fieldCoordinateSystem"`, the top-level field that names the system in a path or map file.
* **`resolveFileSystem(Object marker, FieldCoordinateSystem stated)`** (`FieldCoordinateSystem`): The system a file uses, from its field value and what the caller said. Either can be `null`. With neither, it is `BLUE_WALL`. Throws `IllegalArgumentException` if they disagree or the value is unknown.

## Instance methods

The three flip methods treat every mode except `ROTATIONAL_180` as `MIRROR_X`, including `NONE` and `MIRROR_Y`. Use [AllianceFlipper](alliance-flipper.md) for those two.

* **`flipTranslation(Translation2d point, FlipMode mode, double fieldLengthMeters, double fieldWidthMeters)`** (`Translation2d`): Flips a point to the other alliance.
* **`flipRotation(Rotation2d rot, FlipMode mode)`** (`Rotation2d`): Flips a heading in this coordinate system.
* **`flipPose(Pose2d pose, FlipMode mode, double fieldLengthMeters, double fieldWidthMeters)`** (`Pose2d`): Flips a pose to the other alliance.
* **`minX(double fieldLengthMeters)`** (`double`): Minimum valid X coordinate (`0.0` or `-length / 2`).
* **`minY(double fieldWidthMeters)`** (`double`): Minimum valid Y coordinate (`0.0` or `-width / 2`).
