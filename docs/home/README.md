---
description: >-
  Yet Another Pathing Library (YAPL): zero-dependency geometric polyline following,
  BitSet Theta* navgrid pathfinding, real-time CBF obstacle avoidance, and unified
  external path generators, external polyline planners, and external trajectory generators integration for FRC 2027.
layout:
  width: wide
  title:
    visible: false
  description:
    visible: false
  tableOfContents:
    visible: false
  outline:
    visible: false
  pagination:
    visible: false
---

# Yet Another Pathing Library (YAPL)

<h2 align="center"><mark style="color:$primary;">Yet Another Pathing Library (YAPL)</mark></h2>

<p align="center">Give your FRC 2027 SystemCore swerve robot deterministic pathfinding, smooth polyline following, live opponent avoidance, and one unified setup for standalone YAPL.</p>

<figure><img src=".gitbook/assets/yapl-architecture.png" alt="YAPL pure finite state machine architecture from Blue-origin goal through BitSet Theta*, PolylineFollower, PolarDriveToPose, and CbfObstacleFilter to DriveInterface"><figcaption><p>YAPL runs one clean state machine: plan around obstacles, cruise smoothly along straight polyline legs, lock onto the final pose, and clamp velocities safely around moving robots.</p></figcaption></figure>

<table data-card-size="large" data-view="cards"><thead><tr><th></th><th></th><th></th><th data-hidden data-card-target data-type="content-ref"></th><th data-hidden data-card-cover data-type="image">Cover image</th></tr></thead><tbody><tr><td><i class="fa-rocket">:rocket:</i></td><td><strong>Start Your First Auto Path</strong></td><td>Go from a fresh WPILib 2027 SystemCore project to a simulated swerve robot navigating around obstacles in four guided steps.</td><td><a href="../documentation/tutorials/first-auto-path/README.md">First Auto Path Tutorial</a></td><td><a href=".gitbook/assets/yapl-tratio-and-thetastar.png">yapl-tratio-and-thetastar.png</a></td></tr><tr><td><i class="fa-arrows-turn-to-dots">:arrows_counterclockwise:</i></td><td><strong>external path generators, external polyline planners &amp; external trajectory generators</strong></td><td>Three-way setup guides (Native, YAPL-Only, and Hybrid) plus unified <code>YaplUnifiedSetup</code> and <code>YaplNamedCommands</code>.</td><td><a href="../documentation/how-to/import-external-paths.md">external path generators, external polyline planners &amp; external trajectory generators Guide</a></td><td><a href=".gitbook/assets/yapl-cbf-obstacle-avoidance.png">yapl-cbf-obstacle-avoidance.png</a></td></tr><tr><td><i class="fa-compass">:compass:</i></td><td><strong>Understand How It Works</strong></td><td>Visual explanations of BitSet Theta* line-of-sight smoothing, t-ratio waypoint handoff, and alliance coordinate flipping.</td><td><a href="../documentation/understanding/pure-fsm-and-polyline-following.md">Understanding YAPL</a></td><td><a href=".gitbook/assets/yapl-alliance-flipping.png">yapl-alliance-flipping.png</a></td></tr><tr><td><i class="fa-code">:code:</i></td><td><strong>API &amp; Vendordep Reference</strong></td><td>Complete reference for all 10 packages (<code>yapl-core</code>, <code>yapl-commands3</code>, <code>yapl-commands2</code>), telemetry keys, and tuning defaults.</td><td><a href="../api-reference/README.md">API Reference</a></td><td><a href=".gitbook/assets/yapl-architecture.png">yapl-architecture.png</a></td></tr></tbody></table>

## Single-Source Swerve Config & 3-Tool GUI Sync

Declare your drivetrain once with [`YaplUniversalConfig`](../api-reference/packages/yapl-core-config.md) - either hardcoded in Java (`YaplUniversalConfig.builder()`) or pulled directly from **YAGSL** ([`YagslConfigImporter`](../api-reference/packages/yapl-core-config.md)), **YAMS Swerve** ([`YamsSwerveConfigImporter`](../api-reference/packages/yapl-core-config.md)), or **CTRE Phoenix 6 `TunerConstants`** ([`CtreSwerveConfigImporter`](../api-reference/packages/yapl-core-config.md)). Attach per-library [`YaplConfigOverride`](../api-reference/packages/yapl-core-config.md) modifiers and let [`YaplConfigDriftChecker`](../api-reference/packages/yapl-core-config.md) verify and auto-fix **external path generators** (`settings.json`), **external polyline planners** (`autos/config.json` and `autos/project.json`), and **external trajectory generators** (`.chor`) GUI files automatically.

![YAPL Single-Source Universal Config and 3-Tool GUI Sync](.gitbook/assets/yapl-single-source-config-sync.png)

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
