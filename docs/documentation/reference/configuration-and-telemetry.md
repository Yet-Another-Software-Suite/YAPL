---
icon: sliders
description: >-
  Complete reference of YAPL MotionConstraints defaults, YAMS-style TelemetryVerbosity
  NT4 and DataLog keys, and troubleshooting.
---

# Configuration, Telemetry & Troubleshooting

Quick lookup for YAPL's default limits, YAMS-style **NT4** (NetworkTables 4) and **DataLog** (`.wpilog`) telemetry keys, and common symptoms on **SystemCore** and desktop simulation.

## `MotionConstraints.defaultSwerve()` Reference

| Parameter | Default | Units |
| --- | --- | --- |
| `maxLinearMps` | `4.5` | `m/s` |
| `maxLinearAccelMps2` | `6.0` | `m/s^2` |
| `maxAngularRadPerSec` | `2 * pi` | `rad/s` |
| `maxAngularAccelRadPerSec2` | `4 * pi` | `rad/s^2` |
| `positionToleranceMeters` | `0.04` | `m` |
| `headingToleranceRad` | `0.044` (~2.5 deg) | `rad` |
| `terminalHandoffRadiusMeters` | `1.0` | `m` |
| `stallTimeoutSeconds` | `5.0` | `s` |

## YAMS-Style Telemetry Loop (`withTelemetry` + `updateTelemetry`)

Attach telemetry once during setup on [`MotionController`](../../api-reference/java-reference/core/README.md) or [`DynamicPathFollower`](../../api-reference/java-reference/nav/README.md):

```java
controller.withTelemetry("YAPL", TelemetryVerbosity.HIGH);
```

Then call `controller.updateTelemetry()` once per loop in `periodic()` (Commands v2) or `robotPeriodic()` (Commands v3). Pass a WPILib `DataLog` as the third argument to record every key to `.wpilog` alongside NT4.

## `TelemetryVerbosity` Tiers

* **`LOW`:** `State` (`String`), `GoalPose` (`Pose2d` struct), `DistanceToGoalMeters` (`double`), and `CrossTrackErrorMeters` (`double`).
* **`MID`:** Everything in `LOW`, plus `CurrentPose` (`Pose2d` struct), `CommandedVxMps`, `CommandedVyMps`, `CommandedOmegaRadPerSec`, `TotalReplans` (`long`), and `AvgReplanMicros` (`double`).
* **`HIGH`:** Everything in `MID`, plus live-tunable NT4 entries under `YAPL/Tuning/` (`MaxLinearMps`, `MaxLinearAccelMps2`, `MaxAngularRadPerSec`, `PositionToleranceMeters`, `HeadingToleranceRad`, `TerminalHandoffRadiusMeters`, `StallTimeoutSeconds`) read and applied inside `updateTelemetry()`.

## Troubleshooting

* **Robot moves opposite to intended direction:** Verify [`DriveInterface`](../../api-reference/java-reference/core/README.md) expects robot-relative `ChassisVelocities` and CCW rotation is positive.
* **`startPathfindToPose` returns `NO_PATH` immediately:** Start or goal pose sits inside an inflated [`NavGrid`](../../api-reference/java-reference/nav/README.md) cell. Inspect `navgrid.json` in [YAPL Studio](../how-to/use-yapl-studio.md) or reduce inflation slightly.
* **Nothing publishes to AdvantageScope:** Confirm `.withTelemetry("YAPL", TelemetryVerbosity.HIGH)` is chained on setup and `updateTelemetry()` runs every loop.
* **Robot stalls pinned against a wall without timing out:** Check `stallTimeoutSeconds` in `MotionConstraints` is greater than `0.0`.
