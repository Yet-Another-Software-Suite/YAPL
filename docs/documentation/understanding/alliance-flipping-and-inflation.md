---
icon: arrows-left-right
description: >-
  How YAPL keeps every coordinate in Blue-alliance origin, flips cleanly for Red with
  AllianceFlipper, and inflates NavGrid obstacles by robot bumper radius.
---

# Alliance Flipping & NavGrid Inflation

Every coordinate in YAPL, WPILib 2027, external path generators, external polyline planners, and external trajectory generators is authored in **Blue-alliance origin** (`(0, 0)` at the bottom-left Blue corner, `+X` pointing toward Red, `+Y` pointing left).

## Key Terms on This Page

* **Blue-origin coordinates:** Storing all autonomous poses and [`NavGrid`](../../api-reference/packages/yapl-core-nav.md) obstacles once from the Blue alliance perspective so you never maintain duplicate Red/Blue files.
* **[`AllianceFlipper`](../../api-reference/packages/yapl-core.md):** Transforms `Translation2d`, `Rotation2d`, and `Pose2d` between Blue and Red using either `FlipMode.ROTATIONAL_180` (180-degree field symmetry) or `FlipMode.MIRROR_X` (mirror across the center line).
* **Obstacle inflation:** Expanding every static obstacle outward by your robot's half-diagonal bumper radius plus margin so treating the robot as a center point guarantees the bumpers never touch a wall.

<figure><img src="../.gitbook/assets/yapl-alliance-flipping.png" alt="Field diagram showing Blue-origin coordinates transformed to Red alliance via ROTATIONAL_180 and MIRROR_X alongside NavGrid obstacle inflation"><figcaption><p>Author every goal pose once for Blue. AllianceFlipper mirrors or rotates poses and headings automatically when Driver Station reports Red alliance.</p></figcaption></figure>

## Choosing the Right `FlipMode`

| `FlipMode` | Geometry Transformation | When to Use |
| --- | --- | --- |
| `ROTATIONAL_180` | `(x, y, theta) -> (L - x, W - y, theta + pi)` | Seasons with 180-degree rotational symmetry (for example 2025 REEFSCAPE and 2026 REBUILT). |
| `MIRROR_X` | `(x, y, theta) -> (L - x, y, pi - theta)` | Seasons where Red is a left-right mirror of Blue across the center line (for example 2024 CRESCENDO). |

## Why Inflate by Half-Diagonal Radius?

A rectangular swerve robot rotating mid-path sweeps a circle of radius `hypot(bumperLength / 2, bumperWidth / 2)` (typically `0.45 m` to `0.50 m`). Inflating every static [`NavGrid`](../../api-reference/packages/yapl-core-nav.md) structure by that radius plus `0.05 m` margin ensures the robot can rotate freely anywhere along the planned Theta* polyline without catching a bumper corner.

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
