# YAPL — Yet Another Pathing Library

[![CI](https://github.com/HolyArtist31656/YAPL/actions/workflows/ci.yml/badge.svg)](https://github.com/HolyArtist31656/YAPL/actions/workflows/ci.yml)
[![WPILib](https://img.shields.io/badge/WPILib-2027.0.0--alpha--8-blue)](https://github.com/wpilibsuite/allwpilib/releases)
[![Java](https://img.shields.io/badge/Java-25-orange)](https://openjdk.org/)
[![License: LGPL-3.0](https://img.shields.io/badge/License-LGPL--3.0-green.svg)](LICENSE.txt)

A zero-dependency geometric pathing library for **FRC 2027** combining BLine-style polyline following, any-angle BitSet Theta* navgrid pathfinding, and real-time Control Barrier Function (CBF) obstacle avoidance — driven by one deterministic finite-state machine.

<p align="center">
  <img src="docs/documentation/.gitbook/assets/yapl-architecture.png" alt="YAPL Pure-FSM Architecture" width="900">
</p>

## Documentation

* **Guides & Tutorials:** [YAPL Documentation (`docs/documentation/`)](docs/documentation/README.md)
* **Why YAPL?:** [Why YAPL?](docs/documentation/why-yapl.md)
* **4-Step Tutorial:** [Your First Auto Path](docs/documentation/tutorials/first-auto-path/README.md)
* **How-To Guides:** [NavGrid JSON](docs/documentation/how-to/load-navgrid-json.md) · [Choreo Adapters](docs/documentation/how-to/adapt-choreo-and-pathplanner.md) · [CBF Avoidance](docs/documentation/how-to/avoid-dynamic-obstacles-cbf.md) · [Aim While Driving](docs/documentation/how-to/override-heading-while-driving.md)
* **API Reference:** [API Overview](docs/api-reference/README.md)
* **Changelog:** [Release Notes](docs/changelog/README.md)

## Key Features

* **Zero external dependencies:** `yapl-core` depends only on WPILib 2027 — works with **YAMS**, **YAGSL**, CTRE Phoenix 6, or custom swerve kinematics via a 3-lambda `DriveInterface`.
* **Any-angle `BitSetThetaStarPathfinder`:** Bit-packed `NavGrid` fits in SystemCore CM5 L1 cache and removes jagged grid-A* staircases.
* **BLine-style `PolylineFollower`:** Geometric `t`-ratio projection handoff (`proj >= clamp(1 - r/L, 0, 1)`) and cross-track PID — never chases a ticking stopwatch after a defense bump.
* **Live `CbfObstacleFilter`:** Smoothly deflects around dynamic opponents without full replanning stutter.
* **Split vendordeps (`yapl-core`, `yapl-commands2`, `yapl-commands3`):** Commands v3 wrapper enforces `.whenCanceled(...)` safety so canceled continuations always stop the drivetrain.
* **Built-in `YaplTelemetry`:** Logs `MotionState`, `GoalPose` structs, remaining distance, and cross-track error straight to WPILib `DataLog` / AdvantageScope.

## Installation (WPILib 2027 Vendordep)

Copy the vendordep JSON files you need into your robot project's `vendordeps/` folder:

| Module | File | When to include |
| --- | --- | --- |
| Core | `vendordeps/yapl_core.json` | Always required |
| Commands v3 (2027) | `vendordeps/yapl_commands3.json` | WPILib 2027 Commands v3 projects |
| Commands v2 | `vendordeps/yapl_commands2.json` | WPILib Commands v2 projects |

See [Install YAPL](docs/documentation/tutorials/install-yapl.md) for Maven Local and GradleRIO `2027_alpha7` notes.

## Quick Example (Commands v3)

```java
DriveInterface drive = new DriveInterface(
    swerve::getPose,
    swerve::getFieldVelocities,
    swerve::driveFieldRelative
);

NavGrid grid = NavGridJsonLoader.fromPath(
    Filesystem.getDeployDirectory().toPath().resolve("yapl/navgrid.json")
);

YaplMotionController controller = new YaplMotionController(
    new BitSetThetaStarPathfinder(grid),
    PolylineFollower.defaultSwerve(),
    PolarDriveToPose.defaultSwerve(),
    CbfObstacleFilter.defaultFilter(),
    new AllianceFlipper(16.54, 8.21, FlipMode.ROTATIONAL_180),
    this::isRedAlliance
);
controller.warmup();

Pose2d blueGoal = new Pose2d(3.2, 5.4, Rotation2d.fromDegrees(180));
var autoCmd = YaplCommands3.pathfindToPose(
    controller, drive, driveMechanism, blueGoal, MotionConstraints.defaultSwerve()
);
```

## Visual Guides

<p align="center">
  <img src="docs/documentation/.gitbook/assets/yapl-tratio-and-thetastar.png" alt="BitSet Theta* and PolylineFollower t-ratio handoff" width="850">
</p>

## License

YAPL is licensed under the **GNU Lesser General Public License v3.0 (LGPL-3.0-or-later)**. See [LICENSE.txt](LICENSE.txt) for details.

## Contributing

Contributions, bug reports, and feature requests are welcome! See [CONTRIBUTING.md](CONTRIBUTING.md) to get started.
