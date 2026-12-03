# YAPL - Yet Another Pathing Library

[![CI](https://github.com/HolyArtist31656/YAPL/actions/workflows/ci.yml/badge.svg)](https://github.com/HolyArtist31656/YAPL/actions/workflows/ci.yml)
[![WPILib](https://img.shields.io/badge/WPILib-2027.0.0--alpha--8-blue)](https://github.com/wpilibsuite/allwpilib/releases)
[![Java](https://img.shields.io/badge/Java-25-orange)](https://openjdk.org/)
[![License: LGPL-3.0](https://img.shields.io/badge/License-LGPL--3.0-green.svg)](LICENSE.txt)

A zero-dependency geometric pathing and unified configuration library for **FRC 2027** (`SystemCore`, Java 25, WPILib `2027.0.0-alpha-8`). YAPL combines external polyline planners-style geometric polyline following, any-angle BitSet Theta* navgrid pathfinding, real-time Control Barrier Function (**CBF**) obstacle avoidance, and single-source robot configuration sync across **external path generators**, **external polyline planners**, **external trajectory generators**, and **YAPL**.

<p align="center">
  <img src="docs/documentation/.gitbook/assets/yapl-architecture.png" alt="YAPL Pure-FSM Architecture" width="900">
</p>

## Documentation Map

| Section | Where to Go | What It Covers |
| --- | --- | --- |
| **Start Here** | [YAPL Home](docs/home/README.md) · [Documentation Overview](docs/documentation/README.md) · [Why YAPL?](docs/documentation/why-yapl.md) | Architecture overview, when to pick YAPL, and learning roadmap |
| **Tutorials** | [Install YAPL](docs/documentation/tutorials/install-yapl.md) · [Your First Auto Path (4 Steps)](docs/documentation/tutorials/first-auto-path/README.md) | Vendordep install, `DriveInterface`, `YaplMotionController`, Commands v3, and AdvantageScope |
| **How-To Guides** | [external path generators, external polyline planners, & external trajectory generators](docs/documentation/how-to/import-external-paths.md) · [NavGrid JSON](docs/documentation/how-to/load-navgrid-json.md) · [CBF & aTTC-CBF Avoidance](docs/documentation/how-to/avoid-dynamic-obstacles-cbf.md) · [Aim While Driving](docs/documentation/how-to/override-heading-while-driving.md) · [Coupled Accel & Path Cache](docs/documentation/how-to/coupled-accel-and-path-cache.md) · [Testing & CI Invariants](docs/documentation/how-to/testing-and-ci-invariants.md) | Step-by-step recipes with per-step checks and troubleshooting tables |
| **Understanding** | [Pure-FSM & Polyline Following](docs/documentation/understanding/pure-fsm-and-polyline-following.md) · [Alliance Flipping & Inflation](docs/documentation/understanding/alliance-flipping-and-inflation.md) | Design rationale behind geometric handoffs, bit-packed grids, and coordinate transforms |
| **Reference** | [Configuration & Telemetry Reference](docs/documentation/reference/configuration-and-telemetry.md) · [Full 10-Package API Reference](docs/api-reference/README.md) · [Changelog](docs/changelog/README.md) | Complete public API surface, units, defaults, and release history |

## Key Capabilities

* **Single-source universal robot config ([`YaplUniversalConfig`](docs/api-reference/packages/yapl-core-config.md)):** Pull existing drivetrain parameters directly from **YAGSL** (`deploy/swerve/` JSON via [`YagslConfigImporter`](docs/api-reference/packages/yapl-core-config.md)), **YAMS Swerve** ([`YamsSwerveConfigImporter`](docs/api-reference/packages/yapl-core-config.md)), or **CTRE Phoenix 6 `TunerConstants`** ([`CtreSwerveConfigImporter`](docs/api-reference/packages/yapl-core-config.md)), or declare everything standalone in Java with `YaplUniversalConfig.builder()`.
* **Missing-field & per-tool readiness checks:** Call `inspectCompleteness()` on any builder to see what was imported automatically, which fields are still missing, and whether your setup is ready for **external path generators**, **external polyline planners**, **external trajectory generators**, and **YAPL** (also documented directly in each builder's IDE Javadoc hover).
* **Per-library override modifiers ([`YaplConfigOverride`](docs/api-reference/packages/yapl-core-config.md)):** Apply composable absolute overrides or relative speed/acceleration scalers per tool (`withexternal path generatorsOverride`, `withexternal polyline plannersOverride`, `withexternal trajectory generatorsOverride`, `withYaplOverride`) without duplicating your base drivetrain spec.
* **3-tool GUI verification & auto-fix:** Verify and auto-correct drifted GUI files via read-modify-write across **external path generators** (`deploy/yapl/settings.json` via [`external path generatorsConfigSync`](docs/api-reference/packages/yapl-core-config.md)), **external polyline planners** (`deploy/autos/config.json` and `deploy/autos/project.json` bumper dimensions via [`external polyline plannersConfigSync`](docs/api-reference/packages/yapl-core-config.md)), and **external trajectory generators** (`deploy/external/*.chor` via [`external trajectory generatorsConfigSync`](docs/api-reference/packages/yapl-core-config.md)) using [`YaplConfigDriftChecker`](docs/api-reference/packages/yapl-core-config.md) and [`YaplUnifiedSetup`](docs/api-reference/packages/yapl-core-config.md).
* **Any-angle pathfinding & geometric polyline following:** [`BitSetThetaStarPathfinder`](docs/api-reference/packages/yapl-core-nav.md) plans smooth line-of-sight routes over a bit-packed [`NavGrid`](docs/api-reference/packages/yapl-core-nav.md), while [`PolylineFollower`](docs/api-reference/packages/yapl-core-control.md) tracks segments using geometric `t`-ratio projection so defense bumps never cause time-chasing lurches.
* **Real-time safety & traction limits:** [`CbfObstacleFilter`](docs/api-reference/packages/yapl-core-safety.md) and [`AttcCbfSafetyFilter`](docs/api-reference/packages/yapl-core-safety.md) deflect smoothly around dynamic robots, [`DisabledRobotObstaclePromoter`](docs/api-reference/packages/yapl-core-nav.md) inflates stalled opponents in the grid, and [`CoupledSwerveAccelLimiter`](docs/api-reference/packages/yapl-core-control.md) enforces motor back-EMF, tilt-over, and carpet traction limits.
* **Mechanism triggers & Commands v3 safety:** Fire mechanisms along any path with [`YaplPathEvent`](docs/api-reference/packages/yapl-core-events.md), [`YaplEventRegistry`](docs/api-reference/packages/yapl-core-events.md), and [`YaplNamedCommands`](docs/api-reference/packages/yapl-commands3.md). [`YaplCommands3`](docs/api-reference/packages/yapl-commands3.md) enforces `.whenCanceled(...)` cleanup so interrupted routines always stop the drivetrain.
* **Zero third-party runtime JARs:** `yapl-core` depends only on WPILib `wpimath` and `wpiunits`, keeping hot loops allocation-free and compatible with any swerve library.

## Choose Your Swerve Stack

| Swerve Stack | Entry Point | Imported Automatically |
| --- | --- | --- |
| **YAGSL** (`deploy/swerve/`) | `YaplUniversalConfig.builderFromYagsl(swerveDir)` | Wheel radius, drive gearing, stator current limit, 4 module X/Y offsets, motor type (plus legacy mass/COF/voltage/heading PID) |
| **YAMS Swerve** (`SwerveDriveConfig`) | `YaplUniversalConfig.builderFromYams(swerveConfig)` | Module locations, wheel radius, drive gearing, drive stator current limit, max chassis speed, translation & rotation PIDs |
| **CTRE Phoenix 6** (`TunerConstants`) | `YaplUniversalConfig.builderFromCtre(fl, fr, bl, br)` | All 4 `LocationX`/`LocationY`, `WheelRadius`, `DriveMotorGearRatio`, `SlipCurrent`, `SpeedAt12Volts` |
| **Custom / Hardcoded Java** | `YaplUniversalConfig.builder()` | None; declare all values directly in Java |

## Installation (WPILib 2027 Vendordep)

Copy the vendordep JSON files you need into your robot project's `vendordeps/` folder:

| Module | File | When to Include |
| --- | --- | --- |
| Core | `vendordeps/yapl_core.json` | Always required |
| Commands v3 (2027 default) | `vendordeps/yapl_commands3.json` | WPILib 2027 Commands v3 projects |
| Commands v2 | `vendordeps/yapl_commands2.json` | WPILib Commands v2 projects |

See [Install YAPL](docs/documentation/tutorials/install-yapl.md) for Maven Local publishing and GradleRIO `2027_alpha7` notes.

## Quick Examples (Commands v3)

### 1. Single-Source Config, Per-Library Overrides, & 3-Tool GUI Sync

```java
Path deployDir = Filesystem.getDeployDirectory().toPath();

YaplUniversalConfig config =
    YaplUniversalConfig.builderFromYagsl(deployDir.resolve("swerve"))
        .robotMassKg(58.0)
        .robotMoiKgM2(6.2)
        .maxDriveSpeedMps(4.8)
        .wheelCof(1.2)
        .motorMaxAngularVelocityRadPerSec(500.0)
        .motorMaxTorqueNm(7.09)
        .bumperSizeMeters(0.88, 0.88)
        .maxLinearVelocityMps(4.5)
        .maxLinearAccelerationMps2(10.0)
        .maxAngularVelocityDegPerSec(540.0)
        .maxAngularAccelerationDegPerSec2(720.0)
        .translationPid(5.0, 0.0, 0.0)
        .rotationPid(4.0, 0.0, 0.05)
        .crossTrackPid(0.25, 0.0, 0.0)
        .withexternal path generatorsOverride(
            YaplConfigOverride.builder()
                .scaleMaxLinearVelocity(0.80)
                .translationPid(6.0, 0.0, 0.1)
                .build())
        .build();

YaplUnifiedSetup setup = new YaplUnifiedSetup(swerveBinding, config);
setup.configureexternal path generators((swerve, ppCfg) -> { /* use ppCfg.motionProfile() & ppCfg.translationPid() */ });
setup.configureexternal polyline planners((swerve, externalCfg) -> { /* use externalCfg.crossTrackPid() */ });

// Verify external path generators settings.json, external polyline planners autos/config.json + project.json, and external trajectory generators *.chor
var report = setup.verifyDeployConfigs(deployDir);
if (!report.inSync()) {
  System.err.println(report.formatSummary());
}
```

### 2. Any-Angle Pathfinding & Commands v3 Execution

```java
DriveInterface drive =
    new DriveInterface(swerve::getPose, swerve::getFieldVelocities, swerve::driveFieldRelative);

NavGrid grid =
    NavGridJsonLoader.fromPath(
        Filesystem.getDeployDirectory().toPath().resolve("yapl/navgrid.json"));

YaplMotionController controller =
    new YaplMotionController(
        new BitSetThetaStarPathfinder(grid),
        PolylineFollower.defaultSwerve(),
        PolarDriveToPose.defaultSwerve(),
        CbfObstacleFilter.defaultFilter(),
        new AllianceFlipper(16.54, 8.21, FlipMode.ROTATIONAL_180),
        this::isRedAlliance);
controller.warmup();

Pose2d blueGoal = new Pose2d(3.2, 5.4, Rotation2d.fromDegrees(180));
Command autoCmd =
    YaplCommands3.pathfindToPose(
        controller, drive, driveMechanism, blueGoal, MotionConstraints.defaultSwerve());
```

## Visual Guides

<p align="center">
  <img src="docs/documentation/.gitbook/assets/yapl-single-source-config-sync.png" alt="Single-source config sync across standalone YAPL" width="850">
</p>

<p align="center">
  <img src="docs/documentation/.gitbook/assets/yapl-tratio-and-thetastar.png" alt="BitSet Theta* and PolylineFollower t-ratio handoff" width="850">
</p>

<p align="center">
  <img src="docs/documentation/.gitbook/assets/yapl-cbf-obstacle-avoidance.png" alt="Real-time CBF and aTTC-CBF obstacle avoidance" width="850">
</p>

## License

YAPL is licensed under the **GNU Lesser General Public License v3.0 (LGPL-3.0-or-later)**. See [LICENSE.txt](LICENSE.txt) for details.

## Contributing

Contributions, bug reports, and feature requests are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md) for local verification commands, formatting rules, and documentation standards.

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
