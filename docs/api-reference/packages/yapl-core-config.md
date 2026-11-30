# `yapl.core.config`

Single-source robot configuration, zero-dependency swerve config importers (YAGSL, YAMS Swerve, and CTRE Phoenix 6 `TunerConstants`), per-library override modifiers, unified swerve initialization, and automated GUI drift verification and auto-fix for PathPlanner (`settings.json`, `navgrid.json`), BLine (`autos/config.json`, `autos/project.json`), and Choreo (`.chor`). See [How do I use PathPlanner, BLine, or Choreo with YAPL?](../../documentation/how-to/adapt-choreo-and-pathplanner.md).

## `YaplUniversalConfig`

Single source of truth combining `YaplRobotPhysicalSpec`, `YaplMotionProfile`, base PID gains (`YaplPidGains`), and optional per-library `YaplConfigOverride` modifiers.

* **Standalone hardcoded setup:** `YaplUniversalConfig.builder()` declares every parameter directly in Java with no external config files.
* **Pull from existing swerve config:**
  * `YaplUniversalConfig.builderFromYagsl(Path swerveDir)`: Imports wheel radius, gearing, stator current limit, module X/Y offsets, and motor type from `deploy/swerve/` (supports both YAGSL 2027 and legacy pre-2026.8.05 schemas).
  * `YaplUniversalConfig.builderFromYams(Object swerveDriveConfig)`: Extracts module locations, wheel radius, gearing, current limit, max chassis speed, and translation/rotation PIDs from a YAMS `SwerveDriveConfig` (Commands v2 or v3) via zero-dependency reflection.
  * `YaplUniversalConfig.builderFromCtre(Object fl, Object fr, Object bl, Object br)`: Extracts `LocationX`, `LocationY`, `WheelRadius`, `DriveMotorGearRatio`, `SlipCurrent`, and `SpeedAt12Volts` from CTRE `TunerConstants` `SwerveModuleConstants`.
* **Missing-field & per-tool readiness diagnostics:** `builder.inspectCompleteness()` returns a `ConfigCompletenessReport` listing automatically imported fields, missing required fields, and per-tool readiness (`isReadyFor(Target)`) for PathPlanner, BLine, Choreo, and YAPL. Every builder's Javadoc hover also lists imported, required, and optional capability fields.
* **Per-library overrides & resolution:** `withPathPlannerOverride(...)`, `withBLineOverride(...)`, `withChoreoOverride(...)`, `withYaplOverride(...)`, and `forPathPlanner()`, `forBLine()`, `forChoreo()`, `forYapl()`.

## `YaplConfigOverride`, `YaplLibraryConfig`, `YaplMotionProfile`, & `YaplPidGains`

* `YaplConfigOverride`: Immutable composable modifier (`YaplConfigOverride.builder()`, `andThen(...)`) supporting absolute overrides (max linear/angular vel and accel, tolerances, handoff radius, PIDs, mass, MOI, COF, bumper size) and relative scalers (`scaleMaxLinearVelocity`, `scaleMaxLinearAcceleration`, `scaleMaxAngularVelocity`, `scaleMaxAngularAcceleration`).
* `YaplLibraryConfig`: Resolved effective config handed to PathPlanner, BLine, Choreo, or YAPL (`Target`, `physicalSpec`, `motionProfile`, `translationPid`, `rotationPid`, `crossTrackPid`).
* `YaplMotionProfile` & `YaplPidGains`: Immutable records for shared motion limits, tolerances, and PID gains.

## `YaplRobotPhysicalSpec`

Immutable shared record storing mass (`kg`), **MOI** (Moment of Inertia, `kg*m^2`), wheel radius (`m`), gearing, motor enum string (`VALID_PATHPLANNER_MOTORS`: `krakenX60`, `krakenX60FOC`, `falcon500`, `falcon500FOC`, `vortex`, `NEO`, `CIM`, `miniCIM`), **COF** (Coefficient of Friction), drive current limit (`A`), module offsets, and bumper dimensions.

* `isLeftRightSymmetric()`: Verifies left-right module symmetry required by Choreo.
* `choreoBumperFrontMeters()` / `choreoBumperBackMeters()` / `choreoBumperSideMeters()`: Computes Choreo half-bumper extents from full bumper length, width, and offsets.

## `YaplUnifiedSetup` & `SwerveBinding`

Define your five swerve callbacks once in `YaplUnifiedSetup.SwerveBinding`, pair them with `YaplUniversalConfig` (or `YaplRobotPhysicalSpec`), and wire all four pathers:

* `configurePathPlanner(BiConsumer<SwerveBinding, YaplLibraryConfig>)` (plus `Consumer<SwerveBinding>` overload)
* `configureBLine(BiConsumer<SwerveBinding, YaplLibraryConfig>)`
* `configureChoreo(BiConsumer<SwerveBinding, YaplLibraryConfig>)`
* `configureYapl(BiConsumer<SwerveBinding, YaplLibraryConfig>)`
* `syncDeployConfigs(Path deployDir)`: Auto-fixes all drifted PathPlanner, BLine (`config.json` and `project.json`), and Choreo GUI files via read-modify-write.
* `verifyDeployConfigs(Path deployDir)`: Returns a field-level `YaplConfigDriftChecker.DriftReport`.

## `PathPlannerConfigSync`, `BLineConfigSync`, & `ChoreoConfigSync`

* `PathPlannerConfigSync`: Read-modify-write sync and mismatch detection for `deploy/pathplanner/settings.json` (preserving `pathFolders`, `autoFolders`, and `robotFeatures`) plus `exportNavGridJson(NavGrid)`.
* `BLineConfigSync`: Read-modify-write sync and mismatch detection for `deploy/autos/config.json` (all 7 `kinematic_constraints` defaults, nested or flat) and `deploy/autos/project.json` bumper length/width (preserving Path Groups, linked elements, protrusions, and generator settings).
* `ChoreoConfigSync`: Read-modify-write `.chor` merge using Choreo `Expr` objects (`{"exp": "...", "val": ...}`) while preserving `variables` and `generationFeatures`.

## `YaplConfigDriftChecker`

Backs `./gradlew checkYaplConfigSync` and JUnit configuration parity gates:

* `verifyDeployDirectory(YaplUniversalConfig, Path)` / `syncDeployDirectory(YaplUniversalConfig, Path)` / `assertDeployDirectoryInSync(YaplUniversalConfig, Path)`.
* `verifyFiles(spec, settingsPath, choreoPath)` / `verifyDeployDirectory(spec, deployDir)` / `assertFilesInSync(spec, settingsPath, choreoPath)`.
