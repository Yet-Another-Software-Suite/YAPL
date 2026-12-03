# Why YAPL?

YAPL is a standalone path generation and path following library designed for **SystemCore** and WPILib 2027 **Commands v3**. It keeps your robot moving smoothly around both static field structures and live opponent robots without external pathing dependencies.

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL supports legacy `BLUE_WALL` (2026 REBUILT testing) alongside WPILib 2027 SystemCore `CENTER_RED` via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (`NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## What makes YAPL different

<figure><img src=".gitbook/assets/yapl-standalone-architecture.png" alt="Standalone YAPL architecture showing YAPL Studio, YaplPathImporter, YaplUniversalConfig, FieldCoordinateSystem, NavGrid Theta*, DynamicPathFollower, AttcCbfSafetyFilter, Commands v3, and SystemCore AdvantageScope"><figcaption><p>Standalone YAPL pairs browser authoring and generic JSON import with live obstacle avoidance and Commands v3 execution on SystemCore.</p></figcaption></figure>

* **Zero external pathing dependencies:** `yapl-core` runs on plain WPILib math (`Pose2d`, `Translation2d`, `ChassisVelocities`) with zero `wpilibj` or third-party pathing JARs.
* **Sub-millisecond replanning:** [`BitSetThetaStarPathfinder`](../api-reference/packages/yapl-core-nav.md) uses any-angle Theta* (a grid search that skips jagged corners with direct line-of-sight shortcuts) over a compact [`NavGrid`](../api-reference/packages/yapl-core-nav.md), staying well inside SystemCore's 20 ms loop budget.
* **Live obstacle safety:** [`AttcCbfSafetyFilter`](../api-reference/packages/yapl-core-safety.md) and [`DynamicPathFollower`](../api-reference/packages/yapl-core-nav.md) steer smoothly around moving opponents instead of stopping dead or clipping walls.
* **Built-in browser editor:** [YAPL Studio](how-to/use-yapl-studio.md) (`studio/index.html`) lets you author paths, preview live routing, auto-optimize drive time and heading, and export JSON or Commands v3 Java in a browser.
* **Generic path import:** Already have exported JSON paths? [`YaplPathImporter.importPath(...)`](../api-reference/packages/yapl-core-trajectory.md) detects the JSON layout automatically and turns it into a standalone [`YaplPath`](../api-reference/packages/yapl-core-trajectory.md).
* **Safe Commands v3 bindings:** [`YaplCommands3`](../api-reference/packages/yapl-commands3.md) uses WPILib coroutines (step-by-step robot loops that pause each 20 ms tick) and `.whenCanceled(...)` hooks so `drive.stop()` always runs on abort.

## Module overview

* **Browser path editor (`studio/`):** `studio/index.html`.
* **Static & dynamic grid (`yapl-core`):** [`NavGrid`](../api-reference/packages/yapl-core-nav.md), [`NavGridJsonLoader`](../api-reference/packages/yapl-core-nav.md).
* **Any-angle pathfinding (`yapl-core`):** [`BitSetThetaStarPathfinder`](../api-reference/packages/yapl-core-nav.md), [`BoundedPathCache`](../api-reference/packages/yapl-core-nav.md).
* **Live obstacle following (`yapl-core`):** [`DynamicPathFollower`](../api-reference/packages/yapl-core-nav.md), [`AttcCbfSafetyFilter`](../api-reference/packages/yapl-core-safety.md).
* **Generic JSON path import (`yapl-core`):** [`YaplPath`](../api-reference/packages/yapl-core-trajectory.md), [`YaplPathImporter`](../api-reference/packages/yapl-core-trajectory.md).
* **Swerve hardware config (`yapl-core`):** [`YaplUniversalConfig`](../api-reference/packages/yapl-core-config.md).
* **Commands v3 execution (`yapl-commands3`):** [`YaplCommands3`](../api-reference/packages/yapl-commands3.md), [`YaplNamedCommands`](../api-reference/packages/yapl-commands3.md).
