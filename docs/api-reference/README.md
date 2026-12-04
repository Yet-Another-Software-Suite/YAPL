# Overview

YAPL (Yet Another Pathing Library) is a WPILib vendordep library for FRC robots. It provides fast on-field any-angle pathfinding, closed-loop polyline and trajectory following, Control Barrier Function (CBF) obstacle avoidance, and automatic NetworkTables and DataLog telemetry.

This reference tracks YAPL for WPILib 2027 (`2027_alpha7`), where robot code runs on the SystemCore with Java 25. Command bindings ship for both WPILib Commands v3 (`yapl.commands3`) and Commands v2 (`yapl.commands2`). See [Getting started](getting-started.md) for installation.

## Features

* **Motion control FSM:** [`MotionController`](https://javadocs.yassrobotics.com/yapl/yapl/core/MotionController.html) coordinates pathfinding, trajectory tracking, close-in alignment, stall detection, and alliance flipping in one explicit state machine.
* **Fast on-field pathfinding:** [`NavGrid`](https://javadocs.yassrobotics.com/yapl/yapl/core/nav/NavGrid.html) and [`BitSetThetaStarPathfinder`](https://javadocs.yassrobotics.com/yapl/yapl/core/nav/BitSetThetaStarPathfinder.html) plan any-angle paths around static field geometry and dynamic obstacles with zero heap churn in hot loops.
* **Dynamic avoidance:** [`DynamicPathFollower`](https://javadocs.yassrobotics.com/yapl/yapl/core/nav/DynamicPathFollower.html), [`CbfObstacleFilter`](https://javadocs.yassrobotics.com/yapl/yapl/core/safety/CbfObstacleFilter.html), and [`AttcCbfSafetyFilter`](https://javadocs.yassrobotics.com/yapl/yapl/core/safety/AttcCbfSafetyFilter.html) steer cleanly around moving robots and traffic.
* **Path import and events:** [`PathImporter`](https://javadocs.yassrobotics.com/yapl/yapl/core/trajectory/PathImporter.html), [`AutoPath`](https://javadocs.yassrobotics.com/yapl/yapl/core/trajectory/AutoPath.html), and [`PathEvent`](https://javadocs.yassrobotics.com/yapl/yapl/core/events/PathEvent.html) load PathPlanner, Choreo, BLine, and YAPL Studio paths and fire named events on progress, distance, time, or pose.
* **Unified configuration:** [`PathingConfig`](https://javadocs.yassrobotics.com/yapl/yapl/core/config/PathingConfig.html) imports drivetrain specs from YAGSL, YAMS, or CTRE Tuner X and validates every required field before build.
* **Telemetry and live tuning:** [`PathingTelemetry`](https://javadocs.yassrobotics.com/yapl/yapl/core/telemetry/PathingTelemetry.html) publishes AdvantageScope-ready NT4 and WPILib DataLog signals with `LOW`, `MID`, and `HIGH` verbosity levels.
* **Commands v3 and v2:** [`PathingCommands`](https://javadocs.yassrobotics.com/yapl/yapl/commands3/PathingCommands.html) and [`PathingCommands`](https://javadocs.yassrobotics.com/yapl/yapl/commands2/PathingCommands.html) expose matching command factories for either WPILib command framework.

## Quick navigation

* [Getting started](getting-started.md)
* [Java API overview](java-reference/java.md)
* [Full Javadoc](https://javadocs.yassrobotics.com/yapl/)

## Modules

| Module | Package | Purpose |
| --- | --- | --- |
| `yapl-core` | `yapl.core.*` | Pure-Java pathfinding, control, safety, config, and telemetry |
| `yapl-commands3` | `yapl.commands3` | WPILib 2027 Commands v3 coroutine factories and named commands |
| `yapl-commands2` | `yapl.commands2` | Legacy WPILib Commands v2 `FunctionalCommand` factories |
