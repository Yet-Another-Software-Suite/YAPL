# Core

Core orchestration, drivetrain abstraction, kinematic limits, and field geometry in `yapl.core`.

* [MotionController](motion-controller.md): finite-state machine that coordinates pathfinding, trajectory tracking, close-in alignment, and CBF filtering.
* [DriveInterface](drive-interface.md): hardware-agnostic drivetrain record bridging YAMS, YAGSL, or custom swerve code to YAPL.
* [MotionConstraints](motion-constraints.md): immutable velocity, acceleration, tolerance, handoff, and stall limits.
* [AllianceFlipper](alliance-flipper.md): blue-to-red pose, translation, and heading flipping for rotational and mirrored fields.
* [FieldCoordinateSystem](field-coordinate-system.md): coordinate transforms between `BLUE_WALL` (2023-2026) and WPILib 2027 `CENTER_RED`.
* [MonotonicGoalSequenceGuard](monotonic-goal-sequence-guard.md): ordering, cancel and frame-tag checks for goals received over NT4.
