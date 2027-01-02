# Release checklist: 2027.1.0-beta1

Target: WPILib `2027.1-1.0-beta`, Java 25, tag `v2027.1.0-beta1`.

## Merged feature set

This is the feature set for `main` through PR #56. Each item was checked against the source tree. The PR numbers were not checked against the Git history.

* **`CENTER_RED` default:** `NavGrid`, `AllianceFlipper` and path import use the field-center origin. Files without `fieldCoordinateSystem` are converted from `BLUE_WALL`.
* **Choreo v3:** `ChoreoTrajectory` reads `.traj` schema version 3 only, with event markers and splits. It does not read module forces.
* **CBF:** `MotionController` filters its commands through `CbfObstacleFilter`.
* **aTTC-CBF:** `DynamicPathFollower` uses `AttcCbfSafetyFilter`. `MotionController` does not.
* **Holonomic heading decoupling:** heading is controlled apart from translation, and `MotionController.setRotationOverride(...)` replaces only the angular velocity.

The [changelog](changelog/README.md) lists every change since `v2027.1.0-alpha1`.

## Before tagging

- [ ] Change `2027.1.0-alpha1` to `2027.1.0-beta1` in `build.gradle` (`ext.pubVersion`) and in all three files in `vendordeps/`. They still say alpha1.
- [ ] In the changelog, rename the "Unreleased" section at the top to `v2027.1.0-beta1` with the release date.
- [ ] Run `./gradlew spotlessApply test spotlessCheck --no-daemon`. All tasks must pass.
- [ ] Run `sh scripts/check-docs-and-vendordep.sh`.
- [ ] Run `./gradlew vendordepJsons` and compare `build/maven/yapl_commands2.json` and `yapl_commands3.json` with `vendordeps/`.
- [ ] Merge to `main` and wait for CI to pass.

## Tag and publish

- [ ] Run the **Build and Release YAPL** workflow on `main` with `releaseVersion` set to `2027.1.0-beta1`. It creates the tag, so don't tag by hand.
- [ ] Leave **publish** unchecked to mark the release as a prerelease.
- [ ] Decide on **updateUnversionedJson**. It is checked by default, which moves the unversioned vendordep URLs to this release. Uncheck it if teams on alpha-8 still use those URLs.
- [ ] Check that the `publish-maven-cdn` job passed.
