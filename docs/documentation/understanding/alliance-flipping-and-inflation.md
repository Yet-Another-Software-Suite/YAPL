# Alliance Flipping & NavGrid Inflation

YAPL keeps autonomous routes alliance-independent by authoring paths in a single reference frame and inflating static obstacles outward by your robot's bumper radius.

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL currently supports both the legacy 2023-2026 `BLUE_WALL` coordinate system (for 2026 REBUILT testing) and the WPILib 2027 SystemCore `CENTER_RED` standard via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## Alliance flipping

* **Legacy `BLUE_WALL` (2023-2026):** Paths are authored from the rightmost corner of the Blue alliance wall (`[0, L] x [0, W]`, `+X` toward Red, `+Y` left). `AllianceFlipper` mirrors or rotates poses to Red using `FlipMode.ROTATIONAL_180` or `FlipMode.MIRROR_X`.
* **WPILib 2027 `CENTER_RED`:** Origin `(0, 0)` sits at the center of the field with `+X` facing away from the Red alliance wall toward Blue. Flipping becomes dimension-independent (`(-x, -y, theta + pi)` for 180-degree rotation, `(-x, y, pi - theta)` for mirror-X). See [WPILib 2027 Coordinate System](coordinate-systems-2027.md).

## Why `NavGrid` inflates obstacles

A point-sized pathfinder can plan a path that brushes `0.01 m` from a wall, which causes a real swerve bumper to snag. Before running `BitSetThetaStarPathfinder`, inflate every static obstacle rectangle by at least:

`inflationMeters = hypot(bumperLength / 2, bumperWidth / 2) + 0.05`

Then call `navGrid.sealNarrowGaps(minRobotWidthMeters)` so dead-end pockets behind field structures (such as Tower pockets) are sealed off automatically.
