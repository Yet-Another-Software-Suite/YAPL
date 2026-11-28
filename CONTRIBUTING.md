# Contributing to YAPL

Thanks for helping improve **Yet Another Pathing Library (YAPL)**!

## Architecture Rules
- `yapl-core` must remain **zero-dependency** beyond WPILib 2027 math and DataLog.
- Keep `yapl-commands2` and `yapl-commands3` strictly separated so teams never pull Commands v2 into a Commands v3 project (or vice versa).
- In `yapl-commands3`, always register `.whenCanceled(...)` before `.named(...)` so swerve drives stop cleanly when a continuation is canceled.

## Local Verification Before Opening a PR
```bash
./gradlew spotlessApply spotlessCheck build test
```

## Documentation
- Tutorials, how-to guides, and visual explanations live in `docs/documentation/` (Diátaxis layout).
- Place diagrams in both `docs/documentation/.gitbook/assets/` and `docs/home/.gitbook/assets/` if referenced on the landing page.
