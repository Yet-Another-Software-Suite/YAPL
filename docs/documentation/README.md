---
icon: hand-wave
description: >-
  Student-first guide to Yet Another Pathing Library (YAPL) on WPILib 2027 and SystemCore.
---

# Welcome to YAPL

**Yet Another Pathing Library (YAPL)** gives your FRC swerve robot obstacle-aware pathfinding, smooth geometric polyline following, real-time opponent avoidance, and unified helpers for **external path generators**, **external polyline planners**, and **external trajectory generators**, all with **zero third-party runtime JARs**.

These docs are written for FRC student programmers. You only need basic Java (classes, fields, methods) and a little familiarity with WPILib. Every technical term is explained in plain English the first time it appears on a page and linked to its deep-dive page.

{% hint style="info" %}
YAPL targets **WPILib 2027** (`2027.0.0-alpha-8` / `2027_alpha7`), **Java 25**, and **SystemCore** (FIRST's 2027 robot controller). Java command bindings ship for **Commands v3** (`yapl-commands3`, recommended) and legacy **Commands v2** (`yapl-commands2`).
{% endhint %}

## The Three Layers of YAPL

Every YAPL robot uses three small pieces that fit together cleanly:

1. **[`DriveInterface`](tutorials/first-auto-path/step-1-drive-interface.md):** A 4-method adapter wrapping your swerve drive (`getPose()`, `getRobotRelativeVelocities()`, `driveRobotRelative(...)`, `stop()`).
2. **[`NavGrid`](how-to/load-navgrid-json.md) & [`YaplMotionController`](understanding/pure-fsm-and-polyline-following.md):** Your obstacle map of static field walls plus YAPL's **FSM** (Finite State Machine) that plans paths with **BitSet Theta***, cruises smoothly along straight legs, locks onto the final pose, and clamps velocities safely around moving robots with **CBF** (Control Barrier Function) safety filters.
3. **[`YaplCommands3`](../api-reference/packages/yapl-commands3.md) & [`YaplNamedCommands`](../api-reference/packages/yapl-commands3.md):** Ready-to-run WPILib 2027 Commands v3 wrappers and a unified command registry that also exports to external path generators, external polyline planners, and external trajectory generators.

## Where to Start

| Goal | Start Here |
| --- | --- |
| Brand new to YAPL | [Why YAPL?](why-yapl.md) then [Install YAPL](tutorials/install-yapl.md) |
| Get a simulated robot moving fast | [Your First Auto Path](tutorials/first-auto-path/README.md) (4 guided steps) |
| Already use external path generators | [How do I import exported paths into YAPL?](how-to/import-external-paths.md) |
| Add live opponent avoidance | [How do I avoid dynamic opponents with CBF?](how-to/avoid-dynamic-obstacles-cbf.md) |
| Look up exact class & method signatures | [YAPL API Reference](../api-reference/README.md) |

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
