# Agent Instructions (YAPL)

Yet Another Pathing Library (`Yet-Another-Software-Suite/YAPL`): Java 25, WPILib `2027.1-1.0-beta`, LGPL-3.0-or-later, zero third-party runtime JARs.

## Source of truth

- Code (`yapl-core/`, `yapl-commands2/`, `yapl-commands3/`), `build.gradle`, and `vendordeps/` are the source of truth.
- Human documentation lives under `docs/` (`docs/documentation/SUMMARY.md`). Update `docs/` and `docs/changelog/README.md` in the same PR when public APIs change.

## Build and verify

```sh
./gradlew spotlessCheck test javadoc
sh scripts/check-docs-and-vendordep.sh
```

- Spotless enforces Google Java Format (`1.28.0`, 100-character max line length).
- Report compilation, unit tests, and simulation separately; compiling is not verification.

## WPILib 2027 gotchas

- GradleRIO `2027.1-1.0-beta` requires `wpilibVersion: "2027.1-1"` in vendordep JSONs. It fails the build on any file that still has `wpilibYear`.
- Field poses are `FieldCoordinateSystem.CENTER_RED` by default: origin at the field center, `+X` toward the Blue wall. JSON files without a `fieldCoordinateSystem` field are `BLUE_WALL` and are converted on load.
- Use `ChassisVelocities` (`.vx`, `.vy`, `.omega`), `new Rotation2d()` (no `kZero`), and Commands v3 `.whenCanceled(...)` (never rely on Java `finally` in coroutines).
- Capture immutable return values from WPILib 2027 swerve/math methods (`@NoDiscard`).

## Architecture and boundaries

- `yapl-core`: pure Java motion primitives (`MotionController`, `BitSetThetaStarPathfinder`, `BoundedPathCache`, `PolylineFollower`, `PolarDriveToPose`, `CoupledSwerveAccelLimiter`, `AutoHandoffGenerator`, `CbfObstacleFilter`, `AllianceFlipper`). No command-framework dependency.
- `yapl-commands2` and `yapl-commands3`: thin command adapters; keep vendordep `conflictsWith` intact.
- Never add hardware motor/gyro/camera wrappers here (those belong in YAMS, YAGSL, or YALL).

## Git and PRs

- One feature per branch and PR; squash-merge into `main`.
- Never edit generated vendordep outputs by hand without running the Gradle task.
- Zero em-dashes in documentation; follow `yams-docs-review` conventions (`SystemCore`, `first.robot`, GitBook steppers with `**Check it:**`).
