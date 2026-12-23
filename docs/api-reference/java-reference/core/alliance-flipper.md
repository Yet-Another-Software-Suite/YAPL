# AllianceFlipper

**Package:** `yapl.core`\
**Javadoc:** [`AllianceFlipper`](https://javadocs.yassrobotics.com/yapl/yapl/core/AllianceFlipper.html)

Converts blue-origin field coordinates to red-alliance coordinates by rotating or mirroring the field.

```java
import static org.wpilib.units.Units.Meters;

import yapl.core.AllianceFlipper;
import yapl.core.AllianceFlipper.FlipMode;
```

## Constructors

* **`AllianceFlipper(Distance fieldLength, Distance fieldWidth, FlipMode mode)`**: Creates a flipper from strongly typed WPILib `Distance` dimensions.
* **`AllianceFlipper(double fieldLengthMeters, double fieldWidthMeters, FlipMode mode)`**: Creates a flipper from raw meter values (for example `16.541`, `8.069`).

All poses are measured from the Blue corner (`BLUE_WALL`).

## Flip modes (`FlipMode`)

* **`ROTATIONAL_180`**: turns the field half a turn. `x` and `y` both change.
* **`MIRROR_X`**: reflects along the length of the field. `x` changes and `y` stays the same.
* **`MIRROR_Y`**: reflects across the width of the field. `y` changes and `x` stays the same.
* **`NONE`**: changes nothing.

## Methods

* **`flip(Translation2d point)`** (`Translation2d`): Flips a field translation to the opposite alliance.
* **`flip(Rotation2d heading)`** (`Rotation2d`): Flips a field heading according to `mode`.
* **`flip(Pose2d pose)`** (`Pose2d`): Flips both the translation and heading of a pose.
* **`fieldLength()`** (`Distance`): Returns the configured field length as a WPILib `Distance`.
* **`fieldWidth()`** (`Distance`): Returns the configured field width as a WPILib `Distance`.
* **`getFieldLengthMeters()`** (`double`): Returns the configured field length in meters.
* **`getFieldWidthMeters()`** (`double`): Returns the configured field width in meters.
* **`getMode()`** (`FlipMode`): Returns the configured symmetry mode.
