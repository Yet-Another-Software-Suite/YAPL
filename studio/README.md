# YAPL Studio

Standalone browser-based path editor, live any-angle Theta* obstacle router, and WPILib 2027 Commands v3 code exporter for **YAPL** (Yet Another Pathing Library).

## Features
- Interactive `16.54 x 8.21 m` 2026 REBUILT field with Hubs, sealed Tower pockets, solid Ramp/Trench divider pillars, Bumps, Trenches, and Auto Midline legality check.
- Live client-side any-angle Theta* obstacle routing with full Minkowski opponent inflation and draggable dynamic opponent circles.
- All four `YaplPathEvent.TriggerType` modes (`PROGRESS_RATIO`, `REMAINING_DISTANCE_METERS`, `ELAPSED_TIME`, and draggable `POSE_RADIUS` zones) auto-sorted chronologically by resolved execution time.
- Two-stage **Auto-Optimize** button (curvature-aware drive-time smoothing + travel-aligned intake heading optimization) with 1-click Undo.
- Direct `src/main/deploy/` folder reader (Chrome/Edge File System Access API) for `yapl/yapl_config.json`, `swerve/modules/physicalproperties.json`, and `yapl/commands_manifest.json`, plus 1-click export to YAPL Path JSON, `navgrid.json`, and Commands v3 Java.

## WPILib 2027 Coordinate System Transition
- YAPL Studio currently runs on the legacy 2023-2026 **Blue Wall** field layout (`[0, 16.54] x [0, 8.21] m`) for 2026 REBUILT testing.
- **All of YAPL and YAPL Studio will be updated to use the WPILib 2027 Systemcore `Center/Red` coordinate system (`(0, 0)` at field center, `+X` facing away from Red toward Blue) exclusively once the 2027 game is released.**
