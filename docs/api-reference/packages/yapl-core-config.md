# `yapl.core.config`

Single-source robot physical specification, unified swerve initialization, and drift-checked synchronization for PathPlanner (`settings.json`, `navgrid.json`) and Choreo (`.chor`).

## Core Types

- **`YaplRobotPhysicalSpec`**: Immutable shared drivetrain and bumper record (mass, moment of inertia, wheel radius, gearing, motor type, carpet friction, current limit, module positions, and bumper dimensions/offsets).
- **`YaplUnifiedSetup` & `YaplUnifiedSetup.SwerveBinding`**: Bundles your five swerve callbacks (`poseSupplier`, `poseResetter`, `robotRelativeSpeedsSupplier`, `robotRelativeDriveConsumer`, `shouldFlipForRed`) once and applies them cleanly to PathPlanner, BLine, Choreo, and YAPL, plus one-call `syncDeployConfigs(deployDir)` and `verifyDeployConfigs(deployDir)`.
- **`PathPlannerConfigSync`**: Read-modify-write synchronization (`mergeSettingsJson`, `syncSettingsFile`, `isSettingsInSync`) that preserves your `pathFolders`, `autoFolders`, and `robotFeatures`, plus `exportNavGridJson(NavGrid)`.
- **`ChoreoConfigSync`**: Read-modify-write `.chor` synchronization (`mergeChorJson`, `syncChorFile`, `isChorInSync`) using Choreo `Expr` objects (`{"exp": "...", "val": ...}`) and half-bumper dimensions (`front`, `back`, `side`).
- **`YaplConfigDriftChecker`**: Automated CI drift verifier (`verifyFiles`, `verifyDeployDirectory`, `assertFilesInSync`) backing `./gradlew checkYaplConfigSync`.
