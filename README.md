# YAPL (Yet Another Pathing Library)

Standalone FRC 2027 path generation, obstacle avoidance, and path following for **SystemCore**, Java 25, and WPILib **Commands v3**.

> [!NOTE]
> **WPILib 2027 Coordinate System Transition:** YAPL supports legacy `BLUE_WALL` (2026 REBUILT testing) alongside WPILib 2027 SystemCore `CENTER_RED` via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (`NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.

## What YAPL includes

<p align="center"><img src="docs/documentation/.gitbook/assets/yapl-standalone-architecture.png" alt="Standalone YAPL architecture showing YAPL Studio, YaplPathImporter, YaplUniversalConfig, FieldCoordinateSystem, NavGrid Theta*, DynamicPathFollower, AttcCbfSafetyFilter, Commands v3, and SystemCore AdvantageScope" width="900"></p>

* **YAPL Studio (`studio/index.html`):** Standalone browser path editor with live any-angle Theta* obstacle routing, all four `YaplPathEvent` trigger modes, two-stage Auto-Optimize, and Commands v3 Java export.
* **Fast replanning (`yapl.core.nav`):** Compact `BitSet` `NavGrid`, `BitSetThetaStarPathfinder`, `BoundedPathCache`, and high-level `DynamicPathFollower` with corridor hysteresis and anti-stall recovery.
* **Live collision safety (`yapl.core.safety`):** Soft-yield `AttcCbfSafetyFilter` and `CbfObstacleFilter` keep your robot clear of moving opponents and field structures.
* **Standalone paths & generic import (`yapl.core.trajectory`):** `YaplPath` implements `TrajectorySource` directly, and `YaplPathImporter.importPath(...)` imports exported JSON paths from YAPL Studio or any external generator automatically.
* **Single-source robot config (`yapl.core.config`):** `YaplUniversalConfig` imports swerve hardware values from YAGSL, YAMS, or CTRE Phoenix 6 and writes `deploy/yapl/yapl_config.json`.
* **Commands v3 bindings (`yapl-commands3`):** Coroutine-based `YaplCommands3` and `YaplNamedCommands` with automatic `.whenCanceled(...)` stop hooks.

## Documentation

Read the full GitBook docs under `docs/`:

* **Overview & quick links:** [`docs/home/README.md`](docs/home/README.md)
* **Tutorials, how-tos & concepts:** [`docs/documentation/README.md`](docs/documentation/README.md)
* **API reference:** [`docs/api-reference/README.md`](docs/api-reference/README.md)
* **Changelog:** [`docs/changelog/README.md`](docs/changelog/README.md)
* **YAPL Studio guide:** [`studio/README.md`](studio/README.md)

## Quick build check

```sh
./gradlew spotlessCheck build test javadoc
```
