---
icon: rocket
description: >-
  Four-step tutorial taking you from a fresh WPILib 2027 SystemCore project to a simulated
  swerve robot navigating around obstacles with YAPL.
---

# Your First Auto Path

In this tutorial you will wire a swerve drivetrain to YAPL, build a static field obstacle map, bind a WPILib 2027 **Commands v3** autonomous path, and inspect the live path in **AdvantageScope**.

<figure><img src="../../.gitbook/assets/yapl-tutorial-learning-path.png" alt="Four-step YAPL tutorial learning path: Step 1 DriveInterface, Step 2 NavGrid and FSM, Step 3 Commands v3, Step 4 Sim and AdvantageScope"><figcaption><p>Follow the four steps in order. Every step ends with a Check it verification so you know everything works before moving on.</p></figcaption></figure>

## Before you start (Key Terms)

If you are landing on this tutorial directly, here are the four core terms you will use:

* **[`DriveInterface`](step-1-drive-interface.md):** YAPL's 4-method adapter wrapping your swerve subsystem so YAPL stays independent of your motor controllers.
* **[`NavGrid`](../../how-to/load-navgrid-json.md):** A 2D grid of blocked cells representing static field walls, inflated by your robot's bumper radius.
* **[`MotionController`](../../understanding/pure-fsm-and-polyline-following.md):** YAPL's **FSM** (Finite State Machine) that plans a path around obstacles, cruises along straight polyline segments, and locks onto the final pose.
* **AdvantageScope:** WPILib's log and live-field viewer for checking robot pose, planned paths, and tracking error in simulation and after matches.

## Prerequisites

* YAPL installed in a WPILib 2027 Java 25 project (see [Install YAPL](../install-yapl.md)).
* A swerve drivetrain class that exposes robot pose (`Pose2d`), robot-relative speeds (`ChassisVelocities`), and a robot-relative drive method.

## What You Will Build

1. **Step 1:** Wrap your swerve subsystem in a [`DriveInterface`](../../../api-reference/java-reference/core/README.md).
2. **Step 2:** Create an inflated [`NavGrid`](../../../api-reference/java-reference/nav/README.md), [`AllianceFlipper`](../../../api-reference/java-reference/core/README.md), and [`MotionController`](../../../api-reference/java-reference/core/README.md) with startup `warmup()`.
3. **Step 3:** Bind [`PathingCommands.pathfindToPose(...)`](../../../api-reference/java-reference/commands/pathing-commands.md) and [`NamedCommands`](../../../api-reference/java-reference/commands/pathing-commands.md) in `first.robot.Robot` (with a legacy Commands v2 tab included).
4. **Step 4:** Simulate a Blue and Red autonomous run and verify the path and cross-track error in AdvantageScope.

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `AutoPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
