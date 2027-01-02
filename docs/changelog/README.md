# Changelog

## v2027.1.0-beta1 (release candidate, 2027-01-01)

The first YAPL version for WPILib `2027.1-1.0-beta`. Poses are now measured from the center of the field, so read [Changed: field origin](#changed-field-origin) before you update.

### Changed: field origin

* YAPL now needs WPILib `2027.1-1.0-beta`. The vendordep files use `wpilibVersion` instead of `wpilibYear`.
* **Breaking:** poses are measured from the center of the field, with `+X` toward the Blue wall (`CENTER_RED`), as in WPILib `2027.1-1.0-beta`. They were measured from the Blue corner. This is the new default for [`NavGrid`](../api-reference/java-reference/nav/nav-grid.md), [`AllianceFlipper`](../api-reference/java-reference/core/alliance-flipper.md), [`AutoPath`](../api-reference/java-reference/trajectory/auto-path.md), `PathImporter.fromWaypoints(...)`, `PathImporter.fromBlueOriginSampler(...)` and YAPL Studio. Your code still compiles, but **poses and walls typed in Java must be converted**: [how to update](../documentation/understanding/coordinate-systems-2027.md#update-code-from-an-older-yapl).
* [`PathImporter`](../api-reference/java-reference/trajectory/path-importer.md) and [`NavGridJsonLoader`](../api-reference/java-reference/nav/nav-grid-json-loader.md) convert files that have no `fieldCoordinateSystem` field from the Blue corner origin. You don't need to export old files again.
* New overloads of `importPath`, `importPathJson`, `NavGridJsonLoader.fromPath` and `fromString` take the file's coordinate system. A file that says something else is refused.
* YAPL Studio shows and exports center-of-field poses, and writes `fieldCoordinateSystem` in its path and `navgrid.json` files.
* `AllianceFlipper` has new constructors that take a `FieldCoordinateSystem`. Pass `BLUE_WALL` there and to `NavGrid` to keep the old origin.
* `DynamicPathFollower` and `BitSetThetaStarPathfinder.warmup()` now follow the coordinate system of their `NavGrid`. Before, they assumed the Blue corner.

### Fixed

* Choreo event markers now run at the time set in Choreo. [`PathImporter`](../api-reference/java-reference/trajectory/path-importer.md) used to run all of them halfway through the path.
* Paths with a `MIRROR_Y` or `NONE` [`AllianceFlipper`](../api-reference/java-reference/core/alliance-flipper.md) now have the right velocities on Red. They were flipped as if the mode was `MIRROR_X`, so they did not match the poses.
* The robot no longer swings wide at the corners of a route or circles the goal. [`PolylineFollower`](../api-reference/java-reference/control/polyline-follower.md) now slows down before each corner and before the end, and [`PolarDriveToPose`](../api-reference/java-reference/control/polar-drive-to-pose.md) slows down early enough to stop at the goal. Both leave room for a drivetrain that reaches a new speed a little late. On a square corner at `3 m/s` and `3 m/s^2`, with a drivetrain that reaches a new speed `0.15 s` late, the swing past the corner went from `1.81 m` to `0.22 m`. The new [`PathSpeedLimits`](../api-reference/java-reference/control/path-speed-limits.md) holds the math.
* Routes with a repeated waypoint, and curves drawn as many small bends, now slow the robot down too. [`PathSpeedLimits.cornerSpeedAt(...)`](../api-reference/java-reference/control/path-speed-limits.md) skips repeated points and limits the sideways acceleration on a curve.
* A trajectory that ends at rest now ends on its final pose. When its time was up, `followTrajectory` used to report `ARRIVED` wherever the robot was, up to a meter short. Now it lines up on the final pose the way `pathfindToPose` does.
* A trajectory now slows down for a robot that falls behind, and waits for it. It used to run ahead, so a robot that was held up cut straight across to the final pose, through whatever the path goes around. The final line-up starts within `terminalHandoffRadiusMeters`. A robot that stays stuck reports `STALLED` after `stallTimeoutSeconds`.
* Paths made from waypoints (YAPL Studio files, `PathImporter.fromWaypoints(...)`) now start and end at rest, speed up and slow down at a set acceleration, and slow down for corners. They used to jump straight to the cruise speed. They take a little longer than before.
* [`PathImporter`](../api-reference/java-reference/trajectory/path-importer.md) can read YAPL Studio files again. Studio writes `xMeters` and `yMeters`, and the importer only looked for `x` and `y`. It now also uses the speed and acceleration from Studio's **Robot & Grid** tab.
* `PathImporter` also reads the events in a YAPL Studio file, and the top speed of each waypoint. Every event used to run at a default time or place, such as halfway along the path. A `POSE_RADIUS` event without a position is now an error. It used to run at `(0, 0)`.
* A value you change under `YAPL/Tuning/` now stays when the next path starts. Each path command used to write its own limits over it.
* The default field is now the official 2026 welded field, `16.541 m` by `8.069 m`, in [`AutoPath`](../api-reference/java-reference/trajectory/auto-path.md) and YAPL Studio. It was `16.54 m` by `8.21 m`, so rotated Red paths were `0.141 m` off in Y. Poses converted to the center of the field with the old size were `0.0705 m` off in Y. If you corrected for this in your own code, remove the correction.
* The `navgrid.json` that YAPL Studio exports now has 41 rows instead of 42. Export yours again to get the right field size.
* The vendordep files in `vendordeps/` now match what the build makes. WPILib 2027 refused the old ones with `has invalid year null`.
* `./gradlew` can now be run right after cloning on macOS and Linux.
* The JSON reader for config files no longer turns whole numbers into decimals, such as `2` into `2.0`.
* Corrected the docs where they did not match the code. The most important one: [`DriveInterface`](../api-reference/java-reference/core/drive-interface.md) takes **field-relative** speeds. The tutorial said robot-relative.
* YAPL Studio's field is no longer blurry. It was drawn at a fixed `1100 x 546` pixels and stretched to fit the window, and it ignored high-density screens. It is now drawn at the real screen resolution. Studio's notification text is sharp too, and its buttons, panels and dialog got small polish fixes.

### Documentation

* Rewrote [Your First Auto Path](../documentation/tutorials/first-auto-path/README.md). It now runs in simulation from start to finish, without a real drivetrain.
* Added a way to [install YAPL](../documentation/tutorials/install-yapl.md) by building it yourself.
* Changed the how-to titles to questions, and the wide API tables to lists that fit on a phone.
* Added `scripts/check-docs-and-vendordep.sh`, which checks the docs and vendordep files in CI.

### Added

<<<<<<< ours
* Added Driver Station Tap-to-Go support: [`TouchGoalSubscriber`](../api-reference/java-reference/telemetry/touch-goal-subscriber.md) subscribes to `/YAPL/TouchGoal/*` (`x`, `y`, `headingDeg`, `seqNum`, `cancelSeq`) with monotonic sequence deduplication, field-bounds validation, and cancel priority; added unflipped field-pose pathfinding via [`MotionController.startPathfindToFieldPose(...)`](../api-reference/java-reference/core/motion-controller.md) and [`PathingCommands.pathfindToFieldPose(...)`](../api-reference/java-reference/commands/pathing-commands.md) (Commands v2 and v3); and added a touch-friendly **Tap-to-Go (DS)** mode in YAPL Studio (`studio/index.html`) over NT4 WebSockets (`ws://<robot>:5810/nt/yapl-touch`).
=======
* Added [`YaplPathConstraintValidator`](../api-reference/java-reference/trajectory/yapl-path-constraint-validator.md). It checks a list of `TrajectorySample`s and returns every problem at once: no samples, timestamps that do not increase, `NaN` or infinite values, speed or acceleration over a limit, and poses outside the field.
>>>>>>> theirs
* `./gradlew runTeaserScenarios` simulates a robot that brakes for four corners and a goal. [`YaplTeaserExporter`](../api-reference/java-reference/teaser/yapl-teaser-exporter.md) saves the run for an offline MuJoCo renderer.
* Added [`ChoreoTrajectory`](../api-reference/java-reference/trajectory/choreo-trajectory.md). It reads Choreo `.traj` files (schema version 3) into a WPILib `HolonomicTrajectory`, without ChoreoLib.
* `AllianceFlipper.flip(...)` also takes `ChassisVelocities` and `ChassisAccelerations`.
* Added the test suite `checkYaplConfigSync`. It checks that PathPlanner and Choreo project files describe the same robot as a [`PathingConfig`](../api-reference/java-reference/config/pathing-config.md).
* Added BLine-Lib 2027 `path_elements[]` JSON import in [`PathImporter`](../api-reference/java-reference/trajectory/path-importer.md) (`fromBLineJson(...)` and auto-detection inside `importPath(...)`), including `translation`, `waypoint`, `rotation`, `event_trigger`, and `constraints.max_velocity_meters_per_sec` parsing.
* Added [`AutoPlanConfig`](../api-reference/java-reference/trajectory/auto-plan-config.md) and Commands v3 [`PathingCommands.followAutoPath(...)`](../api-reference/java-reference/commands/pathing-commands.md) for running `AutoPath` trajectories with `EventTracker` callbacks, custom command names, and configurable end-of-path stopping.
* Added unit-safe WPILib 2027 `Measure` constructors, factories, and builders across [`MotionConstraints`](../api-reference/java-reference/core/motion-constraints.md) (`of(...)` and `builder()`), [`MotionProfile`](../api-reference/java-reference/config/motion-profile.md) (`of(...)`), [`PathEvent`](../api-reference/java-reference/events/path-event.md) (`atRemainingDistance`, `atTime`, `atPose`), and [`AllianceFlipper`](../api-reference/java-reference/core/alliance-flipper.md) (`Distance` constructor and `fieldLength()` / `fieldWidth()`).

## v2027.1.0-alpha1 (2026-12-03)

* Repositioned YAPL as a standalone FRC 2027 path generation and path following library (removed all external pathing tool hooks).
* Added **YAPL Studio** (`studio/index.html`) browser path editor with live any-angle Theta* routing, all four `PathEvent` trigger modes, Auto-Optimize, and Commands v3 Java export.
* Added source-agnostic `AutoPath` and `PathImporter.importPath(...)` supporting native YAPL Studio JSON, sampled trajectories, anchor-waypoint files, and generic pose arrays.
* Added `DynamicPathFollower` and `DynamicPathFollowerConfig` for high-level live obstacle avoidance with corridor hysteresis and anti-stall recovery.
* Added native WPILib 2027 `FieldCoordinateSystem.CENTER_RED` and legacy `BLUE_WALL` support in `NavGrid` (YAPL will switch exclusively to `CENTER_RED` once the 2027 game is released).
* Streamlined `PathingConfig` to keep YAGSL, YAMS, and CTRE swerve hardware importers and write `deploy/yapl/yapl_config.json`.

## Unreleased (`main` post-alpha8, 2026-11-30)

* Added [`PathingConfig`](../api-reference/java-reference/config/README.md) supporting standalone hardcoded Java setup (`builder()`) plus zero-dependency swerve config importers for **YAGSL** ([`YagslConfigImporter`](../api-reference/java-reference/config/README.md), 2027 and pre-2026.8.05 legacy schemas), **YAMS Swerve** ([`YamsSwerveConfigImporter`](../api-reference/java-reference/config/README.md)), and **CTRE Phoenix 6 `TunerConstants`** ([`CtreSwerveConfigImporter`](../api-reference/java-reference/config/README.md)).
* Added `ConfigCompletenessReport` (`builder.inspectCompleteness()`) and IDE hover Javadoc on every builder so teams immediately see what was imported, what is still missing, and per-tool readiness across standalone YAPL.
* Added composable per-library override modifiers ([`YaplConfigOverride`](../api-reference/java-reference/config/README.md), [`YaplLibraryConfig`](../api-reference/java-reference/config/README.md), [`MotionProfile`](../api-reference/java-reference/config/README.md), [`PidGains`](../api-reference/java-reference/config/README.md)) for absolute overrides and relative velocity/acceleration scaling.
* Added [`BLineConfigSync`](../api-reference/java-reference/config/README.md) for read-modify-write verification and auto-fix of `deploy/autos/config.json` (all 7 `kinematic_constraints` defaults) and `deploy/autos/project.json` bumper length/width, alongside upgraded [`PathPlannerConfigSync`](../api-reference/java-reference/config/README.md), [`ChoreoConfigSync`](../api-reference/java-reference/config/README.md), [`YaplConfigDriftChecker`](../api-reference/java-reference/config/README.md), and [`YaplUnifiedSetup`](../api-reference/java-reference/config/README.md).
* Added [`PathEvent`](../api-reference/java-reference/events/README.md), [`EventRegistry`](../api-reference/java-reference/events/README.md), [`EventTracker`](../api-reference/java-reference/events/README.md), and [`NamedCommands`](../api-reference/java-reference/commands/pathing-commands.md) for mid-path mechanism triggers.
* Overhauled all four GitBook spaces (`home`, `documentation`, `api-reference`, `changelog`) and root GitHub documentation (`README.md`, `CONTRIBUTING.md`) to the YAMS Diataxis standard with custom diagrams and full API linking.

## v2027.0.0-alpha8 (2026-11-29)

* Added single-source PathPlanner config sync ([`RobotPhysicalSpec`](../api-reference/java-reference/config/README.md), [`PathPlannerConfigSync`](../api-reference/java-reference/config/README.md), [`ChoreoConfigSync`](../api-reference/java-reference/config/README.md)), [`YaplConfigDriftChecker`](../api-reference/java-reference/config/README.md), and `checkYaplConfigSync` Gradle verification task.
* Added [`DisabledRobotObstaclePromoter`](../api-reference/java-reference/nav/README.md) for live disabled-robot inflation in [`NavGrid`](../api-reference/java-reference/nav/README.md) and [`AttcCbfSafetyFilter`](../api-reference/java-reference/safety/README.md) for velocity-bounded adversarial reachability tubes.
* Resolved Nov 29 8-repo line audit defects (A29-03, A29-04, A29-06 to A29-10) and added `yapl.core.config` GitBook API reference.

## v2027.0.0-alpha7 (2026-11-28)

* Added `YaplConcurrencyAndLatencyBudgetTest` verifying sub-500 us/op warm-JVM hot-path execution across 50,000 iterations of [`CoupledSwerveAccelLimiter`](../api-reference/java-reference/control/README.md) and [`BoundedPathCache`](../api-reference/java-reference/nav/README.md).
* Added root `AGENTS.md` + `CLAUDE.md`, full per-package GitBook API reference (`docs/api-reference/packages/`), and CI invariant verification guide.

## v2027.0.0-alpha6 (2026-11-28)

* Added `PathingSafetyInvariantsTest` verifying 1,000-trial [`AllianceFlipper`](../api-reference/java-reference/core/README.md) involution and distance preservation across all `FlipMode`s, `0.02 m` swept obstacle clearance in [`BitSetThetaStarPathfinder`](../api-reference/java-reference/nav/README.md), and 500-trial [`CoupledSwerveAccelLimiter`](../api-reference/java-reference/control/README.md) + [`AutoHandoffGenerator`](../api-reference/java-reference/control/README.md) fuzz bounds.

## v2027.0.0-alpha5 (2026-11-28)

* Added [`CoupledSwerveAccelLimiter`](../api-reference/java-reference/control/README.md) (motor back-EMF taper, CG tilt-over cap, circular carpet skid limit, and X-lock defense gate).
* Added [`BoundedPathCache`](../api-reference/java-reference/nav/README.md) (120-entry LRU pathfinder cache with obstacle-epoch invalidation) and [`AutoHandoffGenerator`](../api-reference/java-reference/control/README.md) (joint corner handoff radius and lateral-accel velocity cap generator).
* Added `YaplEliteFeaturesTest` and GitBook how-to documentation.

## v2027.0.0-alpha4 (2026-11-28)

* Hardened [`CbfObstacleFilter`](../api-reference/java-reference/safety/README.md) with fail-closed center-overlap handling (`dist < 1e-6`) and post-clamp CBF verification.
* Updated [`PolarDriveToPose`](../api-reference/java-reference/control/README.md) `isArrived()` to respect active `rotationOverride` targets and added `YaplMathControlAuditTest`.

## v2027.0.0-alpha1 (2026-11-27)

* Initial 3-module YASS-style architecture (`yapl-core`, `yapl-commands2`, `yapl-commands3`) targeting WPILib `2027.0.0-alpha-8` and Java 25.
* Added [`NavGridJsonLoader`](../api-reference/java-reference/nav/README.md), [`TrajectorySource`](../api-reference/java-reference/trajectory/README.md) and [`ExternalTrajectoryAdapters`](../api-reference/java-reference/trajectory/README.md), optional WPILib `DataLog` struct logging on [`PathingTelemetry`](../api-reference/java-reference/telemetry/README.md), split vendordep manifests with v2/v3 `conflictsWith`, and `.whenCanceled(...)` coroutine safety in [`PathingCommands`](../api-reference/java-reference/commands/pathing-commands.md).

* Added [`YaplPathConstraintValidator`](../api-reference/java-reference/trajectory/yapl-path-constraint-validator.md). It checks a list of `TrajectorySample`s and returns every problem at once: no samples, timestamps that do not increase, `NaN` or infinite values, speed or acceleration over a limit, and poses outside the field.
