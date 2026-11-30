# `yapl.core.events`

Zero-dependency path event markers and a unified command registry that exports to PathPlanner, BLine, Choreo, and YAPL's built-in event runner.

## Core Types

- **`YaplPathEvent`**: Immutable event marker supporting four trigger modes:
  - `YaplPathEvent.atProgress(double tRatio, String eventName)` (normalized segment progress from `0.0` to `1.0`).
  - `YaplPathEvent.atRemainingDistance(double metersFromGoal, String eventName)` (distance left to the goal pose).
  - `YaplPathEvent.atTime(double elapsedSeconds, String eventName)` (elapsed seconds along the path).
  - `YaplPathEvent.atPose(Pose2d triggerPose, double radiusMeters, String eventName)` (enters a field radius around a pose).
- **`YaplEventRegistry<C>`**: Thread-safe registry (`register`, `create`, `bindAllTo`) that exports every registered command to any external pather via a method reference (`NamedCommands::registerCommand`, `FollowPath::registerEventTrigger`, `autoFactory::bind`).
- **`YaplEventTracker`**: Per-path runtime tracker (`update`, `reset`, `firedEventNames`) ensuring each marker fires at most once per run.
- **`YaplNamedCommands`** (in [`yapl.commands3`](yapl-commands3.md)): Ready-to-use WPILib 2027 Commands v3 wrapper with `register`, `bindAllToPathPlanner`, `bindAllToBLine`, `bindAllToChoreo`, and `pathfindWithEvents`.
