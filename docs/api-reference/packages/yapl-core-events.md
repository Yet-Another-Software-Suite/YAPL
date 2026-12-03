# `yapl.core.events`

Zero-dependency path event markers and unified command registry for standalone **YAPL** (`yapl-core`).

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL currently supports both the legacy 2023-2026 `BLUE_WALL` coordinate system (for 2026 REBUILT testing) and the WPILib 2027 SystemCore `CENTER_RED` standard via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## `YaplPathEvent`

Immutable event marker supporting four trigger conditions (`TriggerType`):

* **`YaplPathEvent.atProgress(double tRatio, String eventName)` (`PROGRESS_RATIO`):** Fires when normalized path progress (`0.0` to `1.0`) reaches `tRatio`.
* **`YaplPathEvent.atRemainingDistance(double metersFromGoal, String eventName)` (`REMAINING_DISTANCE_METERS`):** Fires when distance left to the goal drops to `<= metersFromGoal`.
* **`YaplPathEvent.atTime(double elapsedSeconds, String eventName)` (`ELAPSED_TIME`):** Fires when elapsed path time reaches `>= elapsedSeconds`.
* **`YaplPathEvent.atPose(Pose2d triggerPose, double radiusMeters, String eventName)` (`POSE_RADIUS`):** Fires when the robot enters `radiusMeters` of `triggerPose`.
* **`isTriggered(progressRatio, remainingDistanceMeters, elapsedSeconds, pose)`:** Pure boolean predicate.

## `YaplEventRegistry<C>`

Thread-safe generic registry (`C` is typically WPILib Commands v3 `Command`):

* **`register(String name, Supplier<C> commandFactory)`:** Registers a named command factory (fluent).
* **`create(String name)` / `contains(String name)` / `snapshot()` / `clear()`:** Lookup and lifecycle helpers.
* **`bindAllTo(BiConsumer<String, C> registrar)`:** Exports every registered action to a generic `(name, command)` consumer.

## `YaplEventTracker`

* **`YaplEventTracker(List<YaplPathEvent> events)`:** Constructs a per-run tracker.
* **`update(progressRatio, remainingDistanceMeters, elapsedSeconds, currentPose, Consumer<String> onTriggered)`:** Fires each event at most once per run and returns the count fired on this tick.
* **`reset()` / `firedEventNames()`:** Resets or inspects fired events.
