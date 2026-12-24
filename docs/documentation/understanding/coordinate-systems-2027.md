---
icon: compass
description: Where (0, 0) is on the field in 2027, where it was in 2026, and how to convert old poses.
---

# WPILib 2027 Coordinate System

Every pose is measured from a starting point on the field, called the **origin**. WPILib moved it for 2027, starting with `2027.1-1.0-beta`. This page explains the change and what it means for your YAPL code.

## The two systems

* **`BLUE_WALL` (2023 to 2026):** (0, 0) is the right corner of the Blue wall, as seen by the Blue drivers. `+X` points toward Red. Every `x` and `y` on the field is positive.
* **`CENTER_RED` (2027 on):** (0, 0) is the center of the field. `+X` points away from the Red wall, toward Blue. Half the field has negative numbers.

<figure><img src="../.gitbook/assets/yapl-alliance-flipping.png" alt="Two field drawings. In the 2027 one the origin is at the center of the field. In the 2023 to 2026 one it is at the corner of the Blue wall."><figcaption><p>The same field with each origin.</p></figcaption></figure>

These stay the same in both: `+Y` is to the left when you look along `+X`, and turning counterclockwise is positive.

## What YAPL uses

**YAPL uses `CENTER_RED` everywhere by default:** `NavGrid`, `AllianceFlipper`, `AutoPath`, `PathImporter` and YAPL Studio. Write your poses that way, and make sure your drivetrain's pose estimator uses it too.

{% hint style="warning" %}
**Don't mix the two in one robot program.** A `BLUE_WALL` pose used as a `CENTER_RED` one sends the robot to the wrong place. YAPL can't tell the difference from the numbers.
{% endhint %}

## Files from older tools

A path or map file can say which system it uses, in a field at the top level:

```json
{ "fieldCoordinateSystem": "CENTER_RED" }
```

* **With the field:** YAPL uses what it says. YAPL Studio always writes it.
* **Without it:** YAPL reads the file as `BLUE_WALL` and converts it for you. That fits files from 2026 tools.
* **The tool uses the new origin but writes no field:** say so when you load it, with `FieldCoordinateSystem.CENTER_RED` as the last argument of [`importPath`](../../api-reference/java-reference/trajectory/path-importer.md).

## Update code from an older YAPL

Poses and walls typed in Java are not converted. For each one, on a 16.541 m by 8.069 m field:

* `x` becomes `8.2705 - x`, and `y` becomes `4.0345 - y`.
* The heading turns by 180 degrees.
* Speeds along the field change sign. Spin stays the same.

For a wall, convert both corners. The old maximum becomes the new minimum.

To keep the old origin instead, pass `FieldCoordinateSystem.BLUE_WALL` as the last argument of both `new NavGrid(...)` and `new AllianceFlipper(...)`. Give the same flipper to every `AutoPath`.

## Convert a pose

```java
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yapl.core.FieldCoordinateSystem;

Pose2d bluePose = new Pose2d(2.0, 4.0, new Rotation2d());
Pose2d centerPose = FieldCoordinateSystem.blueWallToCenterRed(bluePose, 16.541, 8.069);
// centerPose is x = 6.2705, y = 0.0345, facing 180 degrees
```

The last two numbers are the field's length and width in meters. `centerRedToBlueWall(...)` goes the other way.

## Why the change helps

With the origin in the center, flipping between alliances does not depend on the field size. On a rotated field, (x, y) becomes (-x, -y). A wrong field width can't move your Red poses anymore.
