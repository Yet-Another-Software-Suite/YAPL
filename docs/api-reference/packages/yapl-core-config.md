# `yapl.core.config`

Single-source robot physical specification, unified swerve initialization, and automated CI drift verification for PathPlanner (`settings.json`, `navgrid.json`) and Choreo (`.chor`). See [How do I use PathPlanner, BLine, or Choreo with YAPL?](../../documentation/how-to/adapt-choreo-and-pathplanner.md).

## `YaplRobotPhysicalSpec`

Immutable shared record storing mass (`kg`), **MOI** (Moment of Inertia, `kg*m^2`), wheel radius (`m`), gearing, motor enum string (`VALID_PATHPLANNER_MOTORS`: `krakenX60`, `krakenX60FOC`, `falcon500`, `falcon500FOC`, `vortex`, `NEO`, `CIM`, `miniCIM`), **COF** (Coefficient of Friction), drive current limit (`A`), module offsets, and bumper dimensions.

* `isLeftRightSymmetric()`: Verifies left-right module symmetry required by Choreo.
* `choreoBumperFrontMeters()` / `choreoBumperBackMeters()` / `choreoBumperSideMeters()`: Computes Choreo half-bumper extents from full bumper length, width, and offsets.

## `YaplUnifiedSetup` & `SwerveBinding`

Define your five swerve callbacks (`poseSupplier`, `poseResetter`, `robotRelativeSpeedsSupplier`, `robotRelativeDriveConsumer`, `shouldFlipForRed`) once in `YaplUnifiedSetup.SwerveBinding`, then wire all four pathers cleanly:

* `configurePathPlanner(Consumer<SwerveBinding>)`
* `configureBLine(Consumer<SwerveBinding>)`
* `configureChoreo(Consumer<SwerveBinding>)`
* `configureYapl(Consumer<SwerveBinding>)`
* `syncDeployConfigs(Path deployDir)`: Updates all present `pathplanner/settings.json` and `choreo/*.chor` files from your shared `YaplRobotPhysicalSpec`.
* `verifyDeployConfigs(Path deployDir)`: Returns a `YaplConfigDriftChecker.DriftReport`.

## `PathPlannerConfigSync`

* `mergeSettingsJson(String existingJson, YaplRobotPhysicalSpec spec)`: Read-modify-write merge preserving `pathFolders`, `autoFolders`, and `robotFeatures`.
* `syncSettingsFile(Path settingsPath, YaplRobotPhysicalSpec spec)`: Writes merged JSON back to disk.
* `isSettingsInSync(String existingJson, YaplRobotPhysicalSpec spec)`: Returns `true` when every physical field matches within `1e-6`.
* `exportNavGridJson(NavGrid navGrid)`: Serializes a YAPL [`NavGrid`](yapl-core-nav.md) to PathPlanner's `navgrid.json` format.

## `ChoreoConfigSync`

* `mergeChorJson(String existingChorJson, YaplRobotPhysicalSpec spec)`: Read-modify-write `.chor` merge using Choreo `Expr` objects (`{"exp": "...", "val": ...}`) while preserving `variables` and `generationFeatures`.
* `syncChorFile(Path chorPath, YaplRobotPhysicalSpec spec)` / `isChorInSync(String existingChorJson, YaplRobotPhysicalSpec spec)`.

## `YaplConfigDriftChecker`

Backs the `./gradlew checkYaplConfigSync` CI drift task:

* `DriftReport(boolean inSync, List<String> violations)` with `formatSummary()`.
* `verifyFiles(spec, settingsPath, choreoPath)` / `verifyDeployDirectory(spec, deployDir)` / `assertFilesInSync(spec, settingsPath, choreoPath)`.
