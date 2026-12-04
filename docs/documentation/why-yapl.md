# Why YAPL?

YAPL is a standalone path generation and path following library designed for **SystemCore** and WPILib 2027 **Commands v3**. It keeps your robot moving smoothly around both static field structures and live opponent robots without external pathing dependencies.

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL supports legacy `BLUE_WALL` (2026 REBUILT testing) alongside WPILib 2027 SystemCore `CENTER_RED` via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (`NavGrid`, `AllianceFlipper`, `AutoPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## What makes YAPL different

<figure><img src=".gitbook/assets/yapl-standalone-architecture.png" alt="Standalone YAPL architecture showing YAPL Studio, PathImporter, PathingConfig, FieldCoordinateSystem, NavGrid Theta*, DynamicPathFollower, AttcCbfSafetyFilter, Commands v3, and SystemCore AdvantageScope"><figcaption><p>Standalone YAPL pairs browser authoring and generic JSON import with live obstacle avoidance and Commands v3 execution on SystemCore.</p></figcaption></figure>

* **Zero external pathing dependencies:** `yapl-core` runs on plain WPILib math (`Pose2d`, `Translation2d`, `ChassisVelocities`) with zero `wpilibj` or third-party pathing JARs.
* **Sub-millisecond replanning:** [`BitSetThetaStarPathfinder`](../api-reference/java-reference/nav/README.md) uses any-angle Theta* (a grid search that skips jagged corners with direct line-of-sight shortcuts) over a compact [`NavGrid`](../api-reference/java-reference/nav/README.md), staying well inside SystemCore's 20 ms loop budget.
* **Live obstacle safety:** [`AttcCbfSafetyFilter`](../api-reference/java-reference/safety/README.md) and [`DynamicPathFollower`](../api-reference/java-reference/nav/README.md) steer smoothly around moving opponents instead of stopping dead or clipping walls.
* **Built-in browser editor:** [YAPL Studio](how-to/use-yapl-studio.md) (`studio/index.html`) lets you author paths, preview live routing, auto-optimize drive time and heading, and export JSON or Commands v3 Java in a browser.
* **Generic path import:** Already have exported JSON paths? [`PathImporter.importPath(...)`](../api-reference/java-reference/trajectory/README.md) detects the JSON layout automatically and turns it into a standalone [`AutoPath`](../api-reference/java-reference/trajectory/README.md).
* **Safe Commands v3 bindings:** [`PathingCommands`](../api-reference/java-reference/commands/pathing-commands.md) uses WPILib coroutines (step-by-step robot loops that pause each 20 ms tick) and `.whenCanceled(...)` hooks so `drive.stop()` always runs on abort.

## Module overview

* **Browser path editor (`studio/`):** `studio/index.html`.
* **Static & dynamic grid (`yapl-core`):** [`NavGrid`](../api-reference/java-reference/nav/README.md), [`NavGridJsonLoader`](../api-reference/java-reference/nav/README.md).
* **Any-angle pathfinding (`yapl-core`):** [`BitSetThetaStarPathfinder`](../api-reference/java-reference/nav/README.md), [`BoundedPathCache`](../api-reference/java-reference/nav/README.md).
* **Live obstacle following (`yapl-core`):** [`DynamicPathFollower`](../api-reference/java-reference/nav/README.md), [`AttcCbfSafetyFilter`](../api-reference/java-reference/safety/README.md).
* **Generic JSON path import (`yapl-core`):** [`AutoPath`](../api-reference/java-reference/trajectory/README.md), [`PathImporter`](../api-reference/java-reference/trajectory/README.md).
* **Swerve hardware config (`yapl-core`):** [`PathingConfig`](../api-reference/java-reference/config/README.md).
* **Commands v3 execution (`yapl-commands3`):** [`PathingCommands`](../api-reference/java-reference/commands/pathing-commands.md), [`NamedCommands`](../api-reference/java-reference/commands/pathing-commands.md).
