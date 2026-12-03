---
icon: book-open
description: >-
  Complete API reference for all 10 YAPL packages across yapl-core, yapl-commands3,
  and yapl-commands2 on WPILib 2027 and Java 25.
---

# YAPL API Reference

**Yet Another Pathing Library (YAPL)** is split into three Maven artifacts with **zero third-party runtime JARs**:

* **`yapl-core`:** Pure WPILib 2027 math, pathfinding, polyline following, polar alignment, CBF/aTTC-CBF safety, single-source config sync, and unified events.
* **`yapl-commands3` (Recommended for 2027):** WPILib 2027 Commands v3 coroutine wrappers and unified [`YaplNamedCommands`](packages/yapl-commands3.md).
* **`yapl-commands2` (Legacy):** WPILib Commands v2 `Subsystem`-based wrappers (mutually exclusive with `yapl-commands3`).

## Package Index

| Package | Artifact | What It Provides |
| --- | --- | --- |
| [`yapl.core`](packages/yapl-core.md) | `yapl-core` | `YaplMotionController`, `DriveInterface`, `MotionConstraints`, `AllianceFlipper` |
| [`yapl.core.config`](packages/yapl-core-config.md) | `yapl-core` | `YaplRobotPhysicalSpec`, `YaplUnifiedSetup`, `external path generatorsConfigSync`, `external trajectory generatorsConfigSync`, `YaplConfigDriftChecker` |
| [`yapl.core.control`](packages/yapl-core-control.md) | `yapl-core` | `PolylineFollower`, `PolarDriveToPose`, `CoupledSwerveAccelLimiter`, `AutoHandoffGenerator` |
| [`yapl.core.events`](packages/yapl-core-events.md) | `yapl-core` | `YaplPathEvent`, `YaplEventRegistry`, `YaplEventTracker` |
| [`yapl.core.nav`](packages/yapl-core-nav.md) | `yapl-core` | `NavGrid`, `NavGridJsonLoader`, `BitSetThetaStarPathfinder`, `BoundedPathCache`, `DisabledRobotObstaclePromoter`, `Pathfinder` |
| [`yapl.core.safety`](packages/yapl-core-safety.md) | `yapl-core` | `CbfObstacleFilter`, `AttcCbfSafetyFilter` |
| [`yapl.core.telemetry`](packages/yapl-core-telemetry.md) | `yapl-core` | `YaplTelemetry` (NT4 + WPILib `DataLog`) |
| [`yapl.core.trajectory`](packages/yapl-core-trajectory.md) | `yapl-core` | `TrajectorySource`, `TrajectorySample`, `ExternalTrajectoryAdapters` |
| [`yapl.commands3`](packages/yapl-commands3.md) | `yapl-commands3` | `YaplCommands3`, `YaplNamedCommands` |
| [`yapl.commands2`](packages/yapl-commands2.md) | `yapl-commands2` | `YaplCommands2` |

New to YAPL? Start with [Your First Auto Path](../documentation/tutorials/first-auto-path/README.md) or [How do I import exported paths into YAPL?](../documentation/how-to/import-external-paths.md).

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
