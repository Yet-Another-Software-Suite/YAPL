# Contributing to YAPL

Thank you for helping improve **YAPL (Yet Another Pathing Library)** for FRC 2027 (`SystemCore`, Java 25, WPILib Commands v3).

## Formatting & Build Checks

YAPL enforces **Google Java Format** via Spotless (100-character line limit) and full JUnit 5 verification on every pull request:

```sh
./gradlew spotlessApply
./gradlew spotlessCheck build test javadoc
```

## Code & Documentation Conventions

* **Zero `wpilibj` in `yapl-core`:** Keep `yapl-core` strictly on WPILib math (`Pose2d`, `Translation2d`, `ChassisVelocities`, `Units`) so physics, pathfinding, and CBF logic stay testable off-robot.
* **Commands v3 first:** Put robot command bindings in `yapl-commands3` using coroutines and `.whenCanceled(...)` cleanup hooks.
* **Behavior-based JUnit tests:** Name tests after the invariant or behavior being proved (for example `blueWallAndCenterRedConversionsAreExactInvolutions`).
* **Phone-first GitBook docs:** Keep sentences short, use bold-lead lists instead of wide prose tables, use `first.robot` in examples, and write `SystemCore` (never `roboRIO`).
