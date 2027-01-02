# Java reference

YAPL's Java API splits into ten areas. Core math, pathfinding, and control live in `yapl-core` with zero dependency on any command framework. Thin command factories live in `yapl-commands3` and `yapl-commands2`.

## Package map

* **[Core](core/README.md)** (`yapl.core`): [`MotionController`](core/motion-controller.md), [`DriveInterface`](core/drive-interface.md), [`MotionConstraints`](core/motion-constraints.md), [`AllianceFlipper`](core/alliance-flipper.md), and [`FieldCoordinateSystem`](core/field-coordinate-system.md).
* **[Commands](commands/README.md)** (`yapl.commands3`, `yapl.commands2`): [`PathingCommands`](commands/pathing-commands.md) and [`NamedCommands`](commands/named-commands.md).
* **[Navigation](nav/README.md)** (`yapl.core.nav`): [`NavGrid`](nav/nav-grid.md), [`NavGridJsonLoader`](nav/nav-grid-json-loader.md), [`Pathfinder`](nav/pathfinder.md), [`BitSetThetaStarPathfinder`](nav/bitset-theta-star-pathfinder.md), [`DynamicPathFollower`](nav/dynamic-path-follower.md), [`DynamicPathFollowerConfig`](nav/dynamic-path-follower-config.md), [`DynamicAvoidanceConfig`](nav/dynamic-avoidance-config.md), [`BoundedPathCache`](nav/bounded-path-cache.md), and [`DisabledRobotObstaclePromoter`](nav/disabled-robot-obstacle-promoter.md).
* **[Control](control/README.md)** (`yapl.core.control`): [`PolylineFollower`](control/polyline-follower.md), [`PolarDriveToPose`](control/polar-drive-to-pose.md), [`CoupledSwerveAccelLimiter`](control/coupled-swerve-accel-limiter.md), and [`AutoHandoffGenerator`](control/auto-handoff-generator.md).
* **[Safety](safety/README.md)** (`yapl.core.safety`): [`CbfObstacleFilter`](safety/cbf-obstacle-filter.md) and [`AttcCbfSafetyFilter`](safety/attc-cbf-safety-filter.md).
* **[Trajectory](trajectory/README.md)** (`yapl.core.trajectory`): [`AutoPath`](trajectory/auto-path.md), [`PathImporter`](trajectory/path-importer.md), [`TrajectorySource`](trajectory/trajectory-source.md), and [`TrajectorySample`](trajectory/trajectory-sample.md).
* **[Events](events/README.md)** (`yapl.core.events`): [`PathEvent`](events/path-event.md), [`EventRegistry`](events/event-registry.md), and [`EventTracker`](events/event-tracker.md).
* **[Configuration](config/README.md)** (`yapl.core.config`): [`PathingConfig`](config/pathing-config.md), [`RobotPhysicalSpec`](config/robot-physical-spec.md), [`MotionProfile`](config/motion-profile.md), [`PidGains`](config/pid-gains.md), and importers for YAGSL, YAMS, and CTRE.
* **[Telemetry](telemetry/README.md)** (`yapl.core.telemetry`): [`PathingTelemetry`](telemetry/pathing-telemetry.md) and [`TelemetryVerbosity`](telemetry/telemetry-verbosity.md).
* **[Teaser captures](teaser/README.md)** (`yapl.core.teaser`): [`YaplTeaserExporter`](teaser/yapl-teaser-exporter.md) and the showcase scene for videos.

## Units and conventions

* All distances use **meters** (`m`), linear velocities use **meters per second** (`m/s`), and linear accelerations use **meters per second squared** (`m/s^2`).
* Angles use **radians** (`rad`) and angular rates use **radians per second** (`rad/s`) unless a method name explicitly ends in `Deg` or `DegPerSec`.
* All `ChassisVelocities` going into and out of YAPL are **field-relative**.
