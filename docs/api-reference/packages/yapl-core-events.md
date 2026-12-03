# `yapl.core.events`

Zero-dependency path event markers and unified command registry exporting to standalone YAPL's built-in event tracker. See [Running Mechanism Commands Along a Path](../../documentation/how-to/import-external-paths.md#running-mechanism-commands-along-a-path-unified-yaplnamedcommands).

## `YaplPathEvent`

Immutable event marker supporting four trigger conditions (`TriggerType`):

| Factory Method | Trigger Type | Fires When |
| --- | --- | --- |
| `YaplPathEvent.atProgress(double tRatio, String eventName)` | `PROGRESS_RATIO` | Normalized path progress (`0.0` to `1.0`) reaches `tRatio` |
| `YaplPathEvent.atRemainingDistance(double metersFromGoal, String eventName)` | `REMAINING_DISTANCE_METERS` | Distance left to goal drops to `<= metersFromGoal` |
| `YaplPathEvent.atTime(double elapsedSeconds, String eventName)` | `ELAPSED_TIME` | Path elapsed seconds reaches `>= elapsedSeconds` |
| `YaplPathEvent.atPose(Pose2d triggerPose, double radiusMeters, String eventName)` | `POSE_RADIUS` | Robot enters `radiusMeters` of `triggerPose` |

* `isTriggered(double progressRatio, double remainingDistanceMeters, double elapsedSeconds, Pose2d pose)`: Pure boolean predicate.

## `YaplEventRegistry<C>`

Thread-safe generic registry (`C` is typically WPILib Commands v3 `Command`):

* `register(String name, Supplier<C> commandFactory)`: Registers a named factory (fluent).
* `create(String name)` / `contains(String name)` / `snapshot()` / `clear()`.
* `bindAllTo(BiConsumer<String, C> externalRegistrar)`: Exports every registered action to external path generators (`NamedCommands::registerCommand`), external polyline planners (`FollowPath::registerEventTrigger`), or external trajectory generators (`autoFactory::bind`).

## `YaplEventTracker`

* `YaplEventTracker(List<YaplPathEvent> events)`
* `update(progressRatio, remainingDistanceMeters, elapsedSeconds, currentPose, Consumer<String> onTriggered)`: Fires each event at most once per run and returns the count fired on this tick.
* `reset()` / `firedEventNames()`.

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
