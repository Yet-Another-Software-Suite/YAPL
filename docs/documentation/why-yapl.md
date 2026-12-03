---
icon: circle-question
description: >-
  Plain-English comparison of standalone YAPL for FRC 2027 swerve robots.
---

# Why YAPL?

Every FRC swerve team needs a reliable way to drive from point A to point B in autonomous and assisted teleop. In 2027, teams have four strong options: **external path generators**, **external polyline planners**, **external trajectory generators**, and **YAPL**. YAPL is built to work **either on its own or alongside all three** without locking your robot into third-party runtime dependencies.

## Key Terms Used on This Page

* **GUI (Graphical User Interface):** A visual desktop or web app where you drag waypoints on a picture of the FRC field.
* **Spline vs. Polyline:** A **spline** is a smooth curved polynomial pre-computed before the match; a **polyline** is a chain of straight line segments blended smoothly around corners at runtime using a **t-ratio** (normalized segment progress from `0.0` to `1.0`).
* **BitSet Theta\*:** YAPL's any-angle grid pathfinder that finds straight, obstacle-free lines across a 2D [`NavGrid`](how-to/load-navgrid-json.md) in under `500 us` (half a millisecond) on **SystemCore**.
* **CBF & aTTC-CBF:** A **CBF** (Control Barrier Function) is a real-time velocity safety filter that smoothly deflects your robot around obstacles. **aTTC-CBF** (adversarial Time-to-Collision CBF) predicts where a moving opponent can reach so your robot steers clear early.
* **Vendor library (JAR):** An external Java package installed into your robot project.

<figure><img src=".gitbook/assets/yapl-vendordep-split-architecture.png" alt="YAPL split module architecture showing yapl-core with zero third-party runtime JARs branching into yapl-commands3 for WPILib 2027 and yapl-commands2 for legacy support"><figcaption><p>YAPL keeps all math, pathfinding, safety filters, and config sync inside zero-dependency yapl-core, with thin command bindings for Commands v3 and Commands v2.</p></figcaption></figure>

## How standalone YAPL Compare

| Capability | [external path generators](https://yapl.dev/pplib-getting-started.html) | [external polyline planners](https://docs.external.run/getting-started/quick-start/) | [external trajectory generators](https://external.autos/externallib/getting-started/) | YAPL |
| --- | --- | --- | --- | --- |
| **Visual GUI editor** | Desktop app | Web & desktop app | Desktop app | Optional `navgrid.json` (or reuse any of the 3 GUIs) |
| **Path style** | Bezier splines + AD* pathfinding | Geometric polylines + t-ratio handoffs | Time-optimal physics trajectories | Geometric polylines + BitSet Theta* + external adapters |
| **Live moving-opponent avoidance** | No | No | No | Yes ([`CbfObstacleFilter`](how-to/avoid-dynamic-obstacles-cbf.md) & `AttcCbfSafetyFilter`) |
| **Single-source physics CI check** | Manual GUI sync | Manual config | Manual `.chor` sync | Built in ([`YaplRobotPhysicalSpec`](../api-reference/packages/yapl-core-config.md) + `checkYaplConfigSync`) |
| **Universal command & swerve setup** | external path generators only | external polyline planners only | external trajectory generators only | Yes ([`YaplUnifiedSetup`](../api-reference/packages/yapl-core-config.md) & [`YaplNamedCommands`](../api-reference/packages/yapl-commands3.md)) |
| **Third-party runtime JARs** | Yes | Yes | Yes | **Zero** (pure WPILib 2027 + Java 25) |

<figure><img src=".gitbook/assets/yapl-three-modes-comparison.png" alt="Three ways to run swerve pathing with YAPL: Native developer-intended, YAPL-only, and Hybrid combining visual editors with YAPL safety filters"><figcaption><p>Use YAPL standalone for dynamic on-the-fly pathfinding, or pair it in Hybrid mode with external path generators so you keep your visual editor and gain live safety.</p></figcaption></figure>

## When Should You Choose YAPL?

* **Pick YAPL-Only** if you want live on-the-fly pathfinding around static walls and moving robots in WPILib 2027 **Commands v3** with zero third-party vendor JARs.
* **Pick Hybrid (external path generators / external polyline planners / external trajectory generators + YAPL)** if your drivers or students love designing autos visually in a GUI, and you want YAPL to keep robot physics in sync in **CI** (Continuous Integration), export mechanism commands once via `YaplNamedCommands`, and deflect safely around opponents during matches.

See [How do I import exported paths into YAPL?](how-to/import-external-paths.md) for side-by-side code for all three setups.

## One Swerve Config Across standalone YAPL

Most FRC teams maintain duplicate copies of wheel radius, gear ratio, module offsets, and velocity limits across their swerve config and every pathing GUI. With [`YaplUniversalConfig`](../../api-reference/packages/yapl-core-config.md), YAPL pulls existing values straight from **YAGSL** ([`YagslConfigImporter`](../../api-reference/packages/yapl-core-config.md)), **YAMS Swerve** ([`YamsSwerveConfigImporter`](../../api-reference/packages/yapl-core-config.md)), or **CTRE `TunerConstants`** ([`CtreSwerveConfigImporter`](../../api-reference/packages/yapl-core-config.md)) (or lets you hardcode them via `builder()`), reports any missing fields per tool via `inspectCompleteness()`, applies per-library [`YaplConfigOverride`](../../api-reference/packages/yapl-core-config.md) modifiers, and verifies or auto-fixes **external path generators** ([`external path generatorsConfigSync`](../../api-reference/packages/yapl-core-config.md)), **external polyline planners** ([`external polyline plannersConfigSync`](../../api-reference/packages/yapl-core-config.md)), and **external trajectory generators** ([`external trajectory generatorsConfigSync`](../../api-reference/packages/yapl-core-config.md)) GUI files in place.

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
