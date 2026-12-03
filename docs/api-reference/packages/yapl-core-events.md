# `yapl.core.events`

Zero-dependency path event markers and unified command registry for standalone **YAPL** (`yapl-core`).

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL supports legacy `BLUE_WALL` (2026 REBUILT testing) alongside WPILib 2027 SystemCore `CENTER_RED` via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (`NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## `YaplPathEvent`

Immutable event marker supporting four trigger conditions (`TriggerType`):

* **`YaplPathEvent.atProgress(double tRatio, String eventName)` (`PROGRESS_RATIO`):** Fires when normalized path progress (`0.0` to `1.0`) reaches `tRatio`.
* **`YaplPathEvent.atRemainingDistance(double metersFromGoal, String eventName)` (`REMAINING_DISTANCE_METERS`):** Fires when distance left to the goal drops to `<= metersFromGoal`.
* **`YaplPathEvent.atTime(double elapsedSeconds, String eventName)` (`ELAPSED_TIME`):** Fires when elapsed path time reaches `>= elapsedSeconds`.
* **`YaplPathEvent.atPose(Pose2d triggerPose, double radiusMeters, String eventName)` (`POSE_RADIUS`):** Fires when the robot enters `radiusMeters` of `triggerPose`.
* **`boolean isTriggered(double progressRatio, double remainingDistanceMeters, double elapsedSeconds, Pose2d pose)`:** Pure boolean trigger predicate.

## `YaplEventRegistry<C>`

Thread-safe generic registry (`C` is typically WPILib Commands v3 `Command`):

* **`register(String name, Supplier<C> commandFactory)`:** Registers a named command factory (fluent).
* **`create(String name)` / `contains(String name)` / `snapshot()` / `clear()`:** Lookup and lifecycle helpers.
* **`int bindAllTo(BiConsumer<String, C> registrar)`:** Exports every registered action to a generic `(name, command)` consumer.

## `YaplEventTracker`

Tracks which path events have fired during a single autonomous run so each event triggers at most once:

* **`YaplEventTracker(List<YaplPathEvent> events)`:** Constructs a per-run tracker.
* **`int update(double progressRatio, double remainingDistanceMeters, double elapsedSeconds, Pose2d currentPose, Consumer<String> onTriggered)`:** Fires newly triggered events once and returns how many fired this tick.
* **`void reset()` / `Set<String> firedEventNames()`:** Resets or inspects fired events.
