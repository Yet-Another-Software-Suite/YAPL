# YAPL

Standalone FRC 2027 path generation, live obstacle avoidance, and path following built for **SystemCore**, Java 25, and WPILib **Commands v3**.

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL currently supports both the legacy 2023-2026 `BLUE_WALL` coordinate system (for 2026 REBUILT testing) and the WPILib 2027 SystemCore `CENTER_RED` standard via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## Start here

Pick the path that fits what you need right now:

* **New to YAPL:** Follow [Install YAPL](../documentation/tutorials/install-yapl.md) and [Your First Auto Path](../documentation/tutorials/first-auto-path/README.md) to get a robot driving in simulation.
* **Author routes visually:** Open [Use YAPL Studio](../documentation/how-to/use-yapl-studio.md) to draw paths, place event triggers, and export Commands v3 code.
* **Import existing JSON paths:** Read [Import Exported Paths](../documentation/how-to/import-external-paths.md) to load any exported JSON path with `YaplPathImporter.importPath(...)`.
* **Prepare for 2027 coordinates:** Read [WPILib 2027 Coordinate System](../documentation/understanding/coordinate-systems-2027.md).

## Four core layers

* **YAPL Studio:** Browser-based editor (`studio/index.html`) for waypoints, live Theta* routing, Auto-Optimize, and event triggers.
* **Navigation & Safety (`yapl-core`):** `NavGrid`, `BitSetThetaStarPathfinder`, `DynamicPathFollower`, and `AttcCbfSafetyFilter` with zero `wpilibj` dependencies.
* **Paths & Config (`yapl-core`):** `YaplPath`, source-agnostic `YaplPathImporter`, and `YaplUniversalConfig` (with YAGSL, YAMS, and CTRE swerve hardware importers).
* **Commands v3 (`yapl-commands3`):** Coroutine commands (`YaplCommands3`) and named event triggers (`YaplNamedCommands`) that stop the drivetrain cleanly on cancel.
