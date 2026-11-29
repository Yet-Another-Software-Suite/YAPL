# Changelog

## v2027.0.0-alpha8 (2026-11-29)
- Added single-source PathPlanner and Choreo config sync (YaplRobotPhysicalSpec, PathPlannerConfigSync, ChoreoConfigSync), YaplConfigDriftChecker, and checkYaplConfigSync Gradle verification task.
- Added DisabledRobotObstaclePromoter for live disabled-robot inflation in NavGrid and AttcCbfSafetyFilter for velocity-bounded adversarial reachability tubes.
- Resolved Nov 29 8-repo line audit defects (A29-03, A29-04, A29-06 to A29-10) and added yapl.core.config GitBook API reference.

## v2027.0.0-alpha7 (2026-11-28)
- Added `YaplConcurrencyAndLatencyBudgetTest` verifying sub-500 us/op warm-JVM hot-path execution across 50,000 iterations of `CoupledSwerveAccelLimiter` and `BoundedPathCache`.
- Added root `AGENTS.md` + `CLAUDE.md`, full per-package GitBook API reference (`docs/api-reference/packages/`), and CI invariant verification guide.

## v2027.0.0-alpha6 (2026-11-28)
- Added `PathingSafetyInvariantsTest` verifying 1,000-trial `AllianceFlipper` involution and distance preservation across all `FlipMode`s, `0.02 m` swept obstacle clearance in `BitSetThetaStarPathfinder`, and 500-trial `CoupledSwerveAccelLimiter` + `AutoHandoffGenerator` fuzz bounds.

## v2027.0.0-alpha5 (2026-11-28)
- Added `CoupledSwerveAccelLimiter` (motor back-EMF taper, CG tilt-over cap, circular carpet skid limit, and X-lock defense gate).
- Added `BoundedPathCache` (120-entry LRU pathfinder cache with obstacle-epoch invalidation) and `AutoHandoffGenerator` (joint corner handoff radius and lateral-accel velocity cap generator).
- Added `YaplEliteFeaturesTest` and GitBook how-to documentation.

## v2027.0.0-alpha4 (2026-11-28)
- Hardened `CbfObstacleFilter` with fail-closed center-overlap handling (`dist < 1e-6`) and post-clamp CBF verification.
- Updated `PolarDriveToPose.isArrived()` to respect active `rotationOverride` targets and added `YaplMathControlAuditTest`.

## v2027.0.0-alpha1 (2026-11-27)
- Initial 3-module YASS-style architecture (`yapl-core`, `yapl-commands2`, `yapl-commands3`) targeting WPILib `2027.0.0-alpha-8` and Java 25.
- Added `NavGridJsonLoader`, `TrajectorySource` & `ExternalTrajectoryAdapters`, optional WPILib `DataLog` struct logging on `YaplTelemetry`, split vendordep manifests with v2/v3 `conflictsWith`, and `.whenCanceled(...)` coroutine safety in `YaplCommands3`.
