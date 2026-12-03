# Why YAPL?

YAPL is a standalone path generation and path following library designed for **SystemCore** and WPILib 2027 **Commands v3**. It keeps your robot moving smoothly around both static field structures and live opponent robots without external pathing dependencies.

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL currently supports both the legacy 2023-2026 `BLUE_WALL` coordinate system (for 2026 REBUILT testing) and the WPILib 2027 SystemCore `CENTER_RED` standard via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## What makes YAPL different

* **Zero external pathing dependencies:** `yapl-core` runs on plain WPILib math (`Pose2d`, `Translation2d`, `ChassisVelocities`) with zero `wpilibj` or third-party pathing JARs.
* **Sub-millisecond replanning:** `BitSetThetaStarPathfinder` plans any-angle paths over a flat `BitSet` `NavGrid`, keeping loop times well within SystemCore's 20 ms budget.
* **Live obstacle safety:** `AttcCbfSafetyFilter` and `DynamicPathFollower` steer smoothly around moving opponents instead of stopping dead or clipping walls.
* **Built-in browser editor:** **YAPL Studio** (`studio/index.html`) lets you author paths, preview live Theta* routing, auto-optimize drive time and heading, and export JSON or Commands v3 Java right from a browser.
* **Generic path import:** Already have exported JSON paths from another tool or custom script? `YaplPathImporter.importPath(...)` detects the schema automatically and turns it into a standalone `YaplPath`.
* **Safe Commands v3 bindings:** `YaplCommands3` uses coroutines and `.whenCanceled(...)` hooks so `drive.stop()` always runs if a command is interrupted.

## Quick feature overview

| Capability | Module | Key Classes |
| :--- | :--- | :--- |
| Browser path editor | `studio/` | `studio/index.html` |
| Static & dynamic grid | `yapl-core` | `NavGrid`, `NavGridJsonLoader` |
| Any-angle pathfinding | `yapl-core` | `BitSetThetaStarPathfinder`, `BoundedPathCache` |
| Live obstacle following | `yapl-core` | `DynamicPathFollower`, `AttcCbfSafetyFilter` |
| Generic JSON path import | `yapl-core` | `YaplPath`, `YaplPathImporter` |
| Swerve hardware config | `yapl-core` | `YaplUniversalConfig` |
| Commands v3 execution | `yapl-commands3` | `YaplCommands3`, `YaplNamedCommands` |
