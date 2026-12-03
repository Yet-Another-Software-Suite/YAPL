# `yapl.commands3`

Recommended WPILib 2027 **Commands v3** bindings (`yapl-commands3` artifact). Uses coroutines and
`.whenCanceled(...)` cleanup hooks so `drive.stop()` and `controller.cancel()` always run on abort.
See [Step 3: Bind Commands](../../documentation/tutorials/first-auto-path/step-3-commands-and-buttons.md).

## `YaplCommands3`

* `pathfindToPose(YaplMotionController controller, DriveInterface drive, Mechanism driveMechanism, Pose2d blueGoalPose, MotionConstraints constraints)`: Plans a Theta* path and drives to the goal with live CBF avoidance.
* `driveToPose(YaplMotionController controller, DriveInterface drive, Mechanism driveMechanism, Pose2d blueGoalPose, MotionConstraints constraints)`: Direct polar close-in alignment.
* `followTrajectory(YaplMotionController controller, DriveInterface drive, Mechanism driveMechanism, TrajectorySource source, MotionConstraints constraints)`: Follows any [`YaplPath`](yapl-core-trajectory.md) or custom [`TrajectorySource`](yapl-core-trajectory.md).

## `YaplNamedCommands`

Unified Commands v3 registry for mechanism triggers across standalone **YAPL** paths (backed by
[`yapl.core.events`](yapl-core-events.md)):

* `register(String name, Supplier<Command> commandFactory)`: Register each mechanism command once.
* `create(String name)` / `clear()`.
* `bindAllTo(BiConsumer<String, Command> registrar)`: Exports all registered named commands to any
  generic `(name, command)` consumer.
* `fireTriggered(YaplEventTracker tracker, double progressRatio, double remainingDistanceMeters, double elapsedSeconds, Pose2d currentPose, Consumer<Command> runner)`: Evaluates a [`YaplEventTracker`](yapl-core-events.md) each tick and dispatches newly triggered commands to `coroutine::fork` or a scheduler.

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
