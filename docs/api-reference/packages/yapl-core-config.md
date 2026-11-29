# `yapl.core.config`

Single-source physical robot specification and drift-checked synchronization for PathPlanner (`settings.json`, `navgrid.json`) and Choreo (`.chor`).

## Core Types

- **`YaplRobotPhysicalSpec`**: Immutable canonical drivetrain and bumper record (mass, MOI, wheel radius, gearing, motor type, COF, current limit, module positions, and bumper dimensions/offsets).
- **`PathPlannerConfigSync`**: Read-modify-write synchronization (`mergeSettingsJson`, `syncSettingsFile`, `isSettingsInSync`) that preserves user `pathFolders`, `autoFolders`, and `robotFeatures`, plus `exportNavGridJson(NavGrid)`.
- **`ChoreoConfigSync`**: Read-modify-write `.chor` synchronization (`mergeChorJson`, `syncChorFile`, `isChorInSync`) using Choreo `Expr` objects (`{"exp": "...", "val": ...}`) and half-bumper dimensions (`front`, `back`, `side`).
- **`YaplConfigDriftChecker`**: CI drift verifier (`verifyFiles`, `verifyDeployDirectory`, `assertFilesInSync`) backing `./gradlew checkYaplConfigSync`.
