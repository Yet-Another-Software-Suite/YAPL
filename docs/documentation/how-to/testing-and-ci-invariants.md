# Verify Symmetry, Clearance, and Loop Budgets in CI

Bugs in autonomous math are expensive to discover on a competition field. YAPL ships deterministic pure-Java JUnit 5 verification gates that run in **CI** (Continuous Integration, such as GitHub Actions) on every pull request.

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL currently supports both the legacy 2023-2026 `BLUE_WALL` coordinate system (for 2026 REBUILT testing) and the WPILib 2027 SystemCore `CENTER_RED` standard via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## Key terms

* **Involution:** Flipping a Blue pose to Red and flipping it a second time returns the exact original Blue pose (`flip(flip(pose)) == pose`).
* **Swept obstacle clearance:** Checking that every interpolated point between waypoints stays clear of blocked [`NavGrid`](../../api-reference/packages/yapl-core-nav.md) cells.
* **Warm-JVM latency budget:** Timing hot-loop calls after Java's **JIT** (Just-In-Time) compiler warms up so you measure real SystemCore match performance (`< 500 µs/op`).

{% stepper %}
{% step %}
### Run the full local verification suite

Run formatting, compilation, JUnit tests, and Javadoc verification in one command:

```sh
./gradlew spotlessCheck build test javadoc
```

**Check it:** Confirm `BUILD SUCCESSFUL`, including:
* `FieldCoordinateSystemTest` (exact `BLUE_WALL` / `CENTER_RED` round-trip transforms and `NavGrid` origin checks).
* `PathingSafetyInvariantsTest` (1,000-trial alliance-flip involution, swept `0.02 m` obstacle clearance, and 500-trial accel-limiter/handoff fuzz bounds).
* `YaplConcurrencyAndLatencyBudgetTest` (sub-500 µs (microseconds)/op warm-JVM budget across 50,000 iterations).
* `YaplPathImporterTest` (generic JSON schema auto-detection and Red-alliance flipping).
{% endstep %}

{% step %}
### Keep `spotlessCheck` and `test` in your CI workflow

Include `./gradlew spotlessCheck test` in your GitHub Actions workflow so formatting or math regressions fail before merge.

**Check it:** Push a branch or open a pull request and confirm the `build-and-test` job reports green.
{% endstep %}
{% endstepper %}

## Troubleshooting

* **`spotlessCheck` fails on a pull request:** Run `./gradlew spotlessApply` locally to format Java code to Google Java Format (100-character limit) and commit the result.
