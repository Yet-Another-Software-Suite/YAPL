# Contributing to YAPL

Thank you for contributing to **YAPL (Yet Another Pathing Library)**! Follow these guidelines so every pull request passes CI cleanly and keeps the library fast, dependency-free, and easy for FRC teams to learn.

## Development Environment

* **Java:** JDK 25
* **WPILib:** `2027.0.0-alpha-8` (GradleRIO `frcYear` / `wpilibYear: "2027_alpha7"`)
* **License Header:** All Java source and test files require the LGPL-3.0-or-later SPDX header (`// SPDX-License-Identifier: LGPL-3.0-or-later`).

## Required Pre-PR Verification

Run the full verification suite locally before opening a pull request:

```bash
./gradlew spotlessCheck build test javadoc
```

If Spotless reports formatting differences, auto-format with:

```bash
./gradlew spotlessApply
```

## Code & Architecture Standards

* **Keep `yapl-core` dependency-free:** `yapl-core` must depend only on WPILib `wpimath` and `wpiunits` (no `wpilibj`, no vendor JARs, no third-party JSON or math libraries). Keep command-framework wrappers isolated in `yapl-commands3` and `yapl-commands2`.
* **Hot-loop allocation hygiene:** Keep 50 to 250 Hz pathing, safety filter, and controller loops allocation-free (no per-tick `Stream`, boxed primitives, or fresh arrays).
* **Descriptive behavior-based tests:** Name JUnit 5 tests after the behavior or invariant being proved (for example, `perLibraryOverridesModifyTargetConfigsAndDriveGuiVerificationAndAutoFix`), not dates or audit IDs.
* **Commands v3 safety:** All coroutine commands in `yapl-commands3` must register `.whenCanceled(...)` cleanup so interrupted commands always stop the drivetrain.
* **Javadoc completeness:** Public classes, records, and builders must include clear Javadoc (with units and hover-friendly summaries) and pass `./gradlew javadoc` with zero warnings.

## Documentation & GitBook Standards

When adding or changing public APIs, update the matching pages in `docs/api-reference/packages/`, `docs/documentation/`, and `docs/changelog/README.md`:

* Write in plain English and define FRC or math acronyms on first mention per page.
* Link every mention of a YAPL class or function name to its API reference page.
* Lead with **Commands v3** (`first.robot`, no `RobotContainer`) as the default, with Commands v2 in a secondary tab where applicable.
* Keep tool order consistent across tables and tabs: **external path generators, external polyline planners, external trajectory generators, YAPL**.
* Keep every GitBook tab 100% self-contained (do not reference code defined in another tab).
* Avoid em-dashes and en-dashes in prose; use standard hyphens (`-`) or commas.

## Pull Request Workflow

1. Branch from `main` with a descriptive name (`feat/...`, `fix/...`, `docs/...`).
2. Keep PRs focused on a single feature, bug fix, or documentation slice.
3. Confirm all GitHub Actions (`build-and-test`) and GitBook preview checks are green before requesting merge.
