---
icon: right-left
description: How YAPL turns Blue poses into Red ones, and why walls are drawn bigger.
---

# Alliance Flipping & NavGrid Inflation

You write each pose once, for the Blue alliance. This page explains how YAPL turns it into the Red one. It also explains why the walls on your map must be bigger than the real ones.

## How flipping works

When a path starts, [`MotionController`](../../api-reference/java-reference/core/motion-controller.md) checks which alliance you are on. On Red, it passes the goal through the [`AllianceFlipper`](../../api-reference/java-reference/core/alliance-flipper.md).

There are two kinds of field:

* **Rotated (`ROTATIONAL_180`):** turn the Blue half around the center of the field and you get the Red half. Both `x` and `y` change.
* **Mirrored (`MIRROR_X`):** the Red half is a reflection of the Blue half. `x` changes and `y` stays the same.

For example, take the pose (6.0, 1.0):

* Rotated, it becomes (-6.0, -1.0).
* Mirrored, it becomes (-6.0, 1.0).

The heading flips as well. The field size does not matter here, because (0, 0) is the center of the field.

{% hint style="warning" %}
**The map does not flip.** A [`NavGrid`](../../api-reference/java-reference/nav/nav-grid.md) covers the whole field, so it needs the walls on both halves.
{% endhint %}

An [`AutoPath`](../../api-reference/java-reference/trajectory/auto-path.md) carries its own flipper. Give it the same one as your controller, with `withAllianceFlipper(...)`.

## Why walls are inflated

The planner treats your robot as a single point: its center. A path that keeps the center 1 cm from a wall would drive the bumpers right into it.

So you grow each wall on the map. If a wall is bigger by half your robot's size, the center can go right up to its edge and the bumpers still clear. A robot reaches farthest at its corners, so use half the diagonal:

`inflation = hypot(length / 2, width / 2) + 0.05`

Measure length and width with the bumpers on, in meters. The extra 0.05 m covers small errors in following the path. A 0.80 m square robot needs about 0.62 m.

Inflation costs space. With 0.62 m on both sides, the robot can't plan through a gap narrower than 1.24 m, even though it might fit. If a route you need disappears, check the gap on the map first.

## Closing small gaps

Sometimes a map has a gap that is open on paper but too tight in real life. `navGrid.sealNarrowGaps(minRobotWidthMeters)` blocks those. Call it once, after you add all the walls.

## Where the numbers come from

Poses on this page are measured from the center of the field, with `+X` toward the Blue wall. If you use the older Blue corner origin, the flipper needs the exact field size. See [WPILib 2027 coordinate system](coordinate-systems-2027.md).
