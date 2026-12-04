# Alliance Flipping & NavGrid Inflation

YAPL keeps autonomous routes alliance-independent by authoring paths in a single reference frame and inflating static obstacles outward by your robot's bumper radius.

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL supports legacy `BLUE_WALL` (2026 REBUILT testing) alongside WPILib 2027 SystemCore `CENTER_RED` via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (`NavGrid`, `AllianceFlipper`, `AutoPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## Alliance flipping

<figure><img src="../.gitbook/assets/yapl-alliance-flipping.png" alt="Comparison of WPILib 2027 CENTER_RED field origin at center versus legacy 2023-2026 BLUE_WALL origin at Blue corner"><figcaption><p>WPILib 2027 CENTER_RED places (0, 0) at field center; legacy BLUE_WALL is retained only for 2026 REBUILT testing until 2027 game release.</p></figcaption></figure>

* **Legacy `BLUE_WALL` (2023-2026):** Paths are authored from the rightmost corner of the Blue alliance wall (`[0, L] x [0, W]`, `+X` toward Red, `+Y` left). [`AllianceFlipper`](../../api-reference/java-reference/core/README.md) mirrors or rotates poses to Red using `FlipMode.ROTATIONAL_180` or `FlipMode.MIRROR_X`.
* **WPILib 2027 `CENTER_RED`:** Origin `(0, 0)` sits at the center of the field with `+X` facing away from the Red alliance wall toward Blue. Flipping becomes dimension-independent (`(-x, -y, theta + pi)` for 180-degree rotation, `(-x, y, pi - theta)` for mirror-X). See [WPILib 2027 Coordinate System](coordinate-systems-2027.md).

## Why `NavGrid` inflates obstacles

A point-sized pathfinder can plan a path that brushes `0.01 m` from a wall, which causes a real swerve bumper to snag. Before running [`BitSetThetaStarPathfinder`](../../api-reference/java-reference/nav/README.md), inflate every static obstacle rectangle in [`NavGrid`](../../api-reference/java-reference/nav/README.md) by at least:

`inflationMeters = hypot(bumperLength / 2, bumperWidth / 2) + 0.05`

Then call `navGrid.sealNarrowGaps(minRobotWidthMeters)` so dead-end pockets behind field structures (such as narrow pockets behind field towers) are sealed off automatically.
