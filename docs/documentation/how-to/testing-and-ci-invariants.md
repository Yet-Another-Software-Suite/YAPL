---
icon: flask-vial
description: >-
  Run YAPL's automated CI gates verifying config parity, alliance-flip symmetry, swept
  obstacle clearance, and sub-500 us/op warm-JVM latency budgets.
---

# How do I verify alliance-flip symmetry, swept clearance, and loop budgets in CI?

Bugs in autonomous math are expensive to discover on a competition field. YAPL ships deterministic pure-Java JUnit 5 verification gates and a single-source config drift task that run in **CI** (Continuous Integration, such as GitHub Actions) on every pull request.

## Key Terms on This Page

* **Involution:** A mathematical property where flipping a Blue pose to Red and flipping it a second time returns the exact original Blue pose (`flip(flip(pose)) == pose`).
* **Swept obstacle clearance:** Checking that not only the waypoints, but every interpolated point along the straight line between waypoints, stays clear of blocked [`NavGrid`](../../api-reference/packages/yapl-core-nav.md) cells.
* **Warm-JVM latency budget:** Timing hot-loop calls after Java's **JIT** (Just-In-Time) compiler warms up so you measure real SystemCore match performance (`< 500 us/op`).
* **[`checkYaplConfigSync`](../../api-reference/packages/yapl-core-config.md):** Gradle verification task backed by [`YaplConfigDriftChecker`](../../api-reference/packages/yapl-core-config.md) that fails CI if `settings.json` or `*.chor` drifted from [`YaplRobotPhysicalSpec`](../../api-reference/packages/yapl-core-config.md).

{% stepper %}
{% step %}
### Run the full local verification suite

Run formatting, compilation, unit/fuzz tests, and config parity checks in one command:

```sh
./gradlew spotlessCheck checkYaplConfigSync test
```

**Check it:** Confirm all JUnit tests pass with `BUILD SUCCESSFUL`, including:
* `PathingSafetyInvariantsTest` (1,000-trial alliance-flip involution, swept `0.02 m` obstacle clearance, and 500-trial accel-limiter/handoff fuzz bounds).
* `YaplConcurrencyAndLatencyBudgetTest` (sub-500 us/op warm-JVM budget across 50,000 iterations).
* `external path generatorsAndexternal trajectory generatorsConfigSyncTest` and `YaplConfigDriftCheckerTest`.
{% endstep %}

{% step %}
### Add `checkYaplConfigSync` to your robot's GitHub Actions workflow

In your robot repository's CI workflow, include [`./gradlew checkYaplConfigSync`](testing-and-ci-invariants.md) alongside `./gradlew test` so any un-synced GUI edit to `settings.json` or `*.chor` is caught before merge.

**Check it:** Temporarily change `robotMass` in `settings.json` by `1.0 kg`, run [`./gradlew checkYaplConfigSync`](testing-and-ci-invariants.md), and confirm the check fails loudly with the drifted file path.
{% endstep %}
{% endstepper %}

## Troubleshooting

| Symptom | Likely Cause | Fix |
| --- | --- | --- |
| `spotlessCheck` fails on a pull request | Java formatting does not match Google Java Format (100-char line limit) | Run `./gradlew spotlessApply` locally and commit the formatted diff. |
| [`checkYaplConfigSync`](testing-and-ci-invariants.md) fails after a teammate edited external path generators | GUI file drifted from [`YaplRobotPhysicalSpec`](../../api-reference/packages/yapl-core-config.md) | Update [`YaplRobotPhysicalSpec`](../../api-reference/packages/yapl-core-config.md) in Java and run [`YaplUnifiedSetup.syncDeployConfigs(...)`](../../api-reference/packages/yapl-core-config.md). |

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
