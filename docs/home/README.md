# YAPL

Standalone FRC 2027 path generation, live obstacle avoidance, and path following built for **SystemCore**, Java 25, and WPILib **Commands v3**.

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL supports legacy `BLUE_WALL` (2026 REBUILT testing) alongside WPILib 2027 SystemCore `CENTER_RED` via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (`NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## Start here

Pick the path that fits what you need right now:

* **New to YAPL:** Follow [Install YAPL](../documentation/tutorials/install-yapl.md) and [Your First Auto Path](../documentation/tutorials/first-auto-path/README.md) to get a robot driving in simulation.
* **Author routes visually:** Open [Use YAPL Studio](../documentation/how-to/use-yapl-studio.md) to draw paths, place event triggers, and export Commands v3 code.
* **Import existing JSON paths:** Read [Import Exported Paths](../documentation/how-to/import-external-paths.md) to load any exported JSON path with `YaplPathImporter.importPath(...)`.
* **Prepare for 2027 coordinates:** Read [WPILib 2027 Coordinate System](../documentation/understanding/coordinate-systems-2027.md).

## Core architecture

<figure><img src=".gitbook/assets/yapl-standalone-architecture.png" alt="Standalone YAPL architecture showing YAPL Studio, YaplPathImporter, YaplUniversalConfig, FieldCoordinateSystem, NavGrid Theta*, DynamicPathFollower, AttcCbfSafetyFilter, Commands v3, and SystemCore AdvantageScope"><figcaption><p>Standalone YAPL pipeline from browser authoring and generic JSON import through live obstacle avoidance on SystemCore.</p></figcaption></figure>

* **Authoring & Config:** Browser-based YAPL Studio (`studio/index.html`), source-agnostic `YaplPathImporter`, and `YaplUniversalConfig` (with YAGSL, YAMS, and CTRE swerve hardware importers).
* **Navigation & Safety (`yapl-core`):** `FieldCoordinateSystem`, `NavGrid`, `BitSetThetaStarPathfinder`, `DynamicPathFollower`, and `AttcCbfSafetyFilter` with zero `wpilibj` dependencies.
* **Commands v3 & Telemetry (`yapl-commands3`):** Coroutine commands (`YaplCommands3`), named event triggers (`YaplNamedCommands`), and `YaplTelemetry` for AdvantageScope.
