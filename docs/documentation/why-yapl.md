---
icon: circle-question
description: >-
  Plain-English comparison of PathPlanner, BLine, Choreo, and YAPL for FRC 2027 swerve robots.
---

# Why YAPL?

Every FRC swerve team needs a reliable way to drive from point A to point B in autonomous and assisted teleop. In 2027, teams have four strong options: **PathPlanner**, **BLine**, **Choreo**, and **YAPL**. YAPL is built to work **either on its own or alongside all three** without locking your robot into third-party runtime dependencies.

## Key Terms Used on This Page

* **GUI (Graphical User Interface):** A visual desktop or web app where you drag waypoints on a picture of the FRC field.
* **Spline vs. Polyline:** A **spline** is a smooth curved polynomial pre-computed before the match; a **polyline** is a chain of straight line segments blended smoothly around corners at runtime using a **t-ratio** (normalized segment progress from `0.0` to `1.0`).
* **BitSet Theta\*:** YAPL's any-angle grid pathfinder that finds straight, obstacle-free lines across a 2D [`NavGrid`](how-to/load-navgrid-json.md) in under `500 us` (half a millisecond) on **SystemCore**.
* **CBF & aTTC-CBF:** A **CBF** (Control Barrier Function) is a real-time velocity safety filter that smoothly deflects your robot around obstacles. **aTTC-CBF** (adversarial Time-to-Collision CBF) predicts where a moving opponent can reach so your robot steers clear early.
* **Vendor library (JAR):** An external Java package installed into your robot project.

<figure><img src=".gitbook/assets/yapl-vendordep-split-architecture.png" alt="YAPL split module architecture showing yapl-core with zero third-party runtime JARs branching into yapl-commands3 for WPILib 2027 and yapl-commands2 for legacy support"><figcaption><p>YAPL keeps all math, pathfinding, safety filters, and config sync inside zero-dependency yapl-core, with thin command bindings for Commands v3 and Commands v2.</p></figcaption></figure>

## How PathPlanner, BLine, Choreo, and YAPL Compare

| Capability | [PathPlanner](https://pathplanner.dev/pplib-getting-started.html) | [BLine](https://docs.bline.run/getting-started/quick-start/) | [Choreo](https://choreo.autos/choreolib/getting-started/) | YAPL |
| --- | --- | --- | --- | --- |
| **Visual GUI editor** | Desktop app | Web & desktop app | Desktop app | Optional `navgrid.json` (or reuse any of the 3 GUIs) |
| **Path style** | Bezier splines + AD* pathfinding | Geometric polylines + t-ratio handoffs | Time-optimal physics trajectories | Geometric polylines + BitSet Theta* + external adapters |
| **Live moving-opponent avoidance** | No | No | No | Yes ([`CbfObstacleFilter`](how-to/avoid-dynamic-obstacles-cbf.md) & `AttcCbfSafetyFilter`) |
| **Single-source physics CI check** | Manual GUI sync | Manual config | Manual `.chor` sync | Built in ([`YaplRobotPhysicalSpec`](../api-reference/packages/yapl-core-config.md) + `checkYaplConfigSync`) |
| **Universal command & swerve setup** | PathPlanner only | BLine only | Choreo only | Yes ([`YaplUnifiedSetup`](../api-reference/packages/yapl-core-config.md) & [`YaplNamedCommands`](../api-reference/packages/yapl-commands3.md)) |
| **Third-party runtime JARs** | Yes | Yes | Yes | **Zero** (pure WPILib 2027 + Java 25) |

<figure><img src=".gitbook/assets/yapl-three-modes-comparison.png" alt="Three ways to run swerve pathing with YAPL: Native developer-intended, YAPL-only, and Hybrid combining visual editors with YAPL safety filters"><figcaption><p>Use YAPL standalone for dynamic on-the-fly pathfinding, or pair it in Hybrid mode with PathPlanner, BLine, or Choreo so you keep your visual editor and gain live safety.</p></figcaption></figure>

## When Should You Choose YAPL?

* **Pick YAPL-Only** if you want live on-the-fly pathfinding around static walls and moving robots in WPILib 2027 **Commands v3** with zero third-party vendor JARs.
* **Pick Hybrid (PathPlanner / BLine / Choreo + YAPL)** if your drivers or students love designing autos visually in a GUI, and you want YAPL to keep robot physics in sync in **CI** (Continuous Integration), export mechanism commands once via `YaplNamedCommands`, and deflect safely around opponents during matches.

See [How do I use PathPlanner, BLine, or Choreo with YAPL?](how-to/adapt-choreo-and-pathplanner.md) for side-by-side code for all three setups.

## One Swerve Config Across PathPlanner, BLine, Choreo, and YAPL

Most FRC teams maintain duplicate copies of wheel radius, gear ratio, module offsets, and velocity limits across their swerve config and every pathing GUI. With [`YaplUniversalConfig`](../../api-reference/packages/yapl-core-config.md), YAPL pulls existing values straight from **YAGSL** ([`YagslConfigImporter`](../../api-reference/packages/yapl-core-config.md)), **YAMS Swerve** ([`YamsSwerveConfigImporter`](../../api-reference/packages/yapl-core-config.md)), or **CTRE `TunerConstants`** ([`CtreSwerveConfigImporter`](../../api-reference/packages/yapl-core-config.md)) (or lets you hardcode them via `builder()`), reports any missing fields per tool via `inspectCompleteness()`, applies per-library [`YaplConfigOverride`](../../api-reference/packages/yapl-core-config.md) modifiers, and verifies or auto-fixes **PathPlanner** ([`PathPlannerConfigSync`](../../api-reference/packages/yapl-core-config.md)), **BLine** ([`BLineConfigSync`](../../api-reference/packages/yapl-core-config.md)), and **Choreo** ([`ChoreoConfigSync`](../../api-reference/packages/yapl-core-config.md)) GUI files in place.
