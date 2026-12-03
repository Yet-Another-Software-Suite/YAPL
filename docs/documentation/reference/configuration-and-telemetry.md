---
icon: sliders
description: >-
  Complete reference of YAPL configuration defaults, NT4 and DataLog telemetry keys,
  and master troubleshooting table.
---

# Configuration, Telemetry & Troubleshooting

Quick lookup for YAPL's default limits, **NT4** (NetworkTables 4) / **DataLog** (`.wpilog`) telemetry keys, and common symptoms on **SystemCore** and desktop simulation.

## `MotionConstraints.defaultSwerve()` Reference

| Parameter | Default | Units | Meaning |
| --- | --- | --- | --- |
| Max translation speed | `4.5` | `m/s` | Ceiling on linear chassis velocity |
| Max translation accel | `6.0` | `m/s^2` | Ceiling on linear chassis acceleration |
| Max angular speed | `2 * pi` | `rad/s` | Ceiling on chassis spin rate (`omega`) |
| Position tolerance | `0.05` | `m` | Distance error considered arrived |
| Heading tolerance | `0.05` | `rad` (~2.9 deg) | Angle error considered arrived |

## `YaplTelemetry` NT4 & DataLog Keys

When you instantiate [`new YaplTelemetry("YAPL")`](../../api-reference/packages/yapl-core-telemetry.md) (or [`new YaplTelemetry("YAPL", dataLog)`](../../api-reference/packages/yapl-core-telemetry.md)), YAPL publishes:

| Key | Type | Units | Description |
| --- | --- | --- | --- |
| `YAPL/CurrentPose` | `Pose2d` struct | `m`, `rad` | Measured robot pose passed into `publish(...)` |
| `YAPL/ActiveGoal` | `Pose2d` struct | `m`, `rad` | Active goal pose (flipped for Red when applicable) |
| `YAPL/State` | `String` | enum name | Current [`YaplMotionController.MotionState`](../../api-reference/packages/yapl-core.md) |
| `YAPL/CrossTrackErrorMeters` | `double` | `m` | Perpendicular distance from the active polyline leg |

## Troubleshooting

| Symptom | Likely Cause | Fix |
| --- | --- | --- |
| Robot moves opposite to intended direction | Field-relative vs. robot-relative frame mismatch or inverted gyro | Verify [`DriveInterface`](../../api-reference/packages/yapl-core.md) expects robot-relative `ChassisVelocities` and CCW rotation is positive. |
| `startPathfindToPose` enters `FAULT` immediately | Start or goal pose is inside an inflated [`NavGrid`](../../api-reference/packages/yapl-core-nav.md) cell | Inspect the inflated grid in AdvantageScope or reduce inflation margin slightly. |
| Jerky transition right before the goal | Custom controller skipped [`PolarDriveToPose.seedVelocity(...)`](../../api-reference/packages/yapl-core-control.md) | Let [`YaplMotionController`](../../api-reference/packages/yapl-core.md) manage the handoff automatically; it seeds velocity on every transition. |
| Robot stalls pinned against a wall without timing out | Only checking position tolerance instead of both position and heading progress | YAPL requires both position and heading progress to reset its stall timer cleanly. |
| [`checkYaplConfigSync`](../../documentation/how-to/testing-and-ci-invariants.md) fails in CI | external path generators `settings.json` or external trajectory generators `*.chor` was edited outside Java | Update [`YaplRobotPhysicalSpec`](../../api-reference/packages/yapl-core-config.md) and call [`YaplUnifiedSetup.syncDeployConfigs(...)`](../../api-reference/packages/yapl-core-config.md). |

## Universal Config, Swerve Importers, & Per-Library Overrides

| Class / Method | Purpose | API Reference |
| --- | --- | --- |
| `YaplUniversalConfig.builder()` | Standalone hardcoded Java config with missing-field readiness report | [`yapl.core.config`](../../api-reference/packages/yapl-core-config.md) |
| `YaplUniversalConfig.builderFromYagsl(Path)` | Pulls wheel radius, gearing, current limit, module offsets, and motor type from `deploy/swerve/` | [`YagslConfigImporter`](../../api-reference/packages/yapl-core-config.md) |
| `YaplUniversalConfig.builderFromYams(Object)` | Extracts swerve geometry, limits, and PIDs from YAMS `SwerveDriveConfig` (zero-dependency reflection) | [`YamsSwerveConfigImporter`](../../api-reference/packages/yapl-core-config.md) |
| `YaplUniversalConfig.builderFromCtre(fl, fr, bl, br)` | Extracts geometry, gearing, slip current, and 12 V speed from CTRE `TunerConstants` | [`CtreSwerveConfigImporter`](../../api-reference/packages/yapl-core-config.md) |
| `YaplConfigOverride` | Composable per-library absolute overrides and relative speed/accel scalers | [`YaplConfigOverride`](../../api-reference/packages/yapl-core-config.md) |
| `external polyline plannersConfigSync` | Read-modify-write verification and auto-fix for `autos/config.json` and `autos/project.json` | [`external polyline plannersConfigSync`](../../api-reference/packages/yapl-core-config.md) |
| `YaplConfigDriftChecker.syncDeployDirectory(...)` | Auto-fixes drifted external path generators, external polyline planners, and external trajectory generators GUI files against each tool's effective config | [`YaplConfigDriftChecker`](../../api-reference/packages/yapl-core-config.md) |

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
