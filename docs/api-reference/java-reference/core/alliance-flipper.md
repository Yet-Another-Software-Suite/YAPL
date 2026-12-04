# AllianceFlipper

**Package:** `yapl.core`\
**Javadoc:** [`AllianceFlipper`](https://javadocs.yassrobotics.com/yapl/yapl/core/AllianceFlipper.html)

Converts blue-origin field coordinates to red-alliance coordinates using either 180-degree rotational symmetry or X-axis mirror symmetry.

```java
import yapl.core.AllianceFlipper;
import yapl.core.AllianceFlipper.FlipMode;
```

## Constructor

```java
public AllianceFlipper(
    double fieldLengthMeters, double fieldWidthMeters, FlipMode mode)
```

* **`fieldLengthMeters`**: full field length along X in meters (for example `16.54`).
* **`fieldWidthMeters`**: full field width along Y in meters (for example `8.21`).
* **`mode`**: `FlipMode.ROTATIONAL_180` (point-symmetric fields) or `FlipMode.MIRRORED_X` (mirror-symmetric fields).

## Methods

| Method | Returns | Description |
| --- | --- | --- |
| `flip(Translation2d point)` | `Translation2d` | Flips a field translation to the opposite alliance |
| `flip(Rotation2d heading)` | `Rotation2d` | Flips a field heading according to `mode` |
| `flip(Pose2d pose)` | `Pose2d` | Flips both translation and heading of a pose |
| `getFieldLengthMeters()` | `double` | Configured field length in meters |
| `getFieldWidthMeters()` | `double` | Configured field width in meters |
| `getMode()` | `FlipMode` | Configured symmetry mode |
