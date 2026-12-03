# `yapl.commands3`

Recommended WPILib 2027 **Commands v3** bindings (`yapl-commands3` artifact). Uses coroutines and `.whenCanceled(...)` cleanup hooks so `drive.stop()` and `controller.cancel()` always run on abort. See [Step 3: Bind Commands (v3 & v2)](../../documentation/tutorials/first-auto-path/step-3-commands-and-buttons.md).

## `YaplCommands3`

* `pathfindToPose(YaplMotionController controller, DriveInterface drive, Mechanism driveMechanism, Pose2d blueGoalPose, MotionConstraints constraints)`: Plans a Theta* path and drives to the goal with live CBF avoidance.
* `driveToPose(YaplMotionController controller, DriveInterface drive, Mechanism driveMechanism, Pose2d blueGoalPose, MotionConstraints constraints)`: Direct polar close-in alignment.
* `followTrajectory(YaplMotionController controller, DriveInterface drive, Mechanism driveMechanism, TrajectorySource source, MotionConstraints constraints)`: Follows any adapted external trajectory generators, external path generators, or polyline [`TrajectorySource`](yapl-core-trajectory.md).

## `YaplNamedCommands`

Unified Commands v3 registry for mechanism triggers across **external path generators**, **external polyline planners**, **external trajectory generators**, and **YAPL** (backed by [`yapl.core.events`](yapl-core-events.md)):

* `register(String name, Supplier<Command> commandFactory)`: Register each mechanism command once.
* `create(String name)` / `clear()`.
* `bindAllToexternal path generators(BiConsumer<String, Command> pathPlannerRegistrar)`
* `bindAllToexternal polyline planners(BiConsumer<String, Command> externalRegistrar)`
* `bindAllToexternal trajectory generators(BiConsumer<String, Command> externalRegistrar)`
* `fireTriggered(YaplEventTracker tracker, double progressRatio, double remainingDistanceMeters, double elapsedSeconds, Pose2d currentPose, Consumer<Command> runner)`: Evaluates a [`YaplEventTracker`](yapl-core-events.md) each tick and dispatches newly triggered commands to `coroutine::fork` or a scheduler.
