---
icon: compass
description: Where (0, 0) is on the field in 2026, where it moves in 2027, and what YAPL uses.
---

# WPILib 2027 Coordinate System

Every pose is measured from a starting point on the field, called the **origin**. For the 2027 game, WPILib moves it. This page explains the change and what it means for your YAPL code.

## The two systems

* **`BLUE_WALL` (2023 to 2026):** (0, 0) is the right corner of the Blue wall, as seen by the Blue drivers. `+X` points toward Red. Every `x` and `y` on the field is positive.
* **`CENTER_RED` (2027 on):** (0, 0) is the center of the field. `+X` points away from the Red wall, toward Blue. Half the field has negative numbers.

<figure><img src="../.gitbook/assets/yapl-alliance-flipping.png" alt="Two field drawings. In the 2027 one the origin is at the center of the field. In the 2023 to 2026 one it is at the corner of the Blue wall."><figcaption><p>The same field with each origin.</p></figcaption></figure>

These stay the same in both: `+Y` is to the left when you look along `+X`, and turning counterclockwise is positive.

## What YAPL uses today

{% hint style="warning" %}
**Write your poses in `BLUE_WALL` for now.** When the 2027 game is released, all of YAPL moves to `CENTER_RED`: `NavGrid`, `AllianceFlipper`, `AutoPath` and YAPL Studio.
{% endhint %}

Only some classes understand `CENTER_RED` already:

* **Ready:** [`FieldCoordinateSystem`](../../api-reference/java-reference/core/field-coordinate-system.md), which converts poses, and [`NavGrid`](../../api-reference/java-reference/nav/nav-grid.md), when you pass it to the constructor.
* **`BLUE_WALL` only:** [`AllianceFlipper`](../../api-reference/java-reference/core/alliance-flipper.md), [`NavGridJsonLoader`](../../api-reference/java-reference/nav/nav-grid-json-loader.md), [`DynamicPathFollower`](../../api-reference/java-reference/nav/dynamic-path-follower.md) and YAPL Studio.

Don't mix the two in one robot program.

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

With the origin in the center, flipping between alliances no longer needs the field size. On a rotated field, (x, y) becomes (-x, -y). A wrong field width can't move your Red poses anymore.
