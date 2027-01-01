---
icon: sliders
description: Default limits, telemetry keys, and fixes for common problems.
---

# Configuration, Telemetry & Troubleshooting

## Default limits

`MotionConstraints.defaultSwerve()` gives you these values:

* **`maxLinearMps`:** 4.5 m/s
* **`maxLinearAccelMps2`:** 6.0 m/s^2
* **`maxAngularRadPerSec`:** 2 pi rad/s (one turn per second)
* **`maxAngularAccelRadPerSec2`:** 4 pi rad/s^2
* **`positionToleranceMeters`:** 0.04 m
* **`headingToleranceRad`:** 0.044 rad (2.5 degrees)
* **`terminalHandoffRadiusMeters`:** 1.0 m
* **`stallTimeoutSeconds`:** 5.0 s (0 turns the check off)

To change them, see [`MotionConstraints`](../../api-reference/java-reference/core/motion-constraints.md).

## Turn telemetry on

Add this once, when you create the controller:

```java
controller.withTelemetry("YAPL", TelemetryVerbosity.MID);
```

Then call `controller.updateTelemetry()` in `robotPeriodic()`. The first argument is the name of the table.

To save the values in a log file too, pass a WPILib `DataLog` as the third argument.

## Telemetry keys

All keys are under `YAPL/`, or the name you chose.

At `LOW` and above:

* **`State`:** what the controller is doing. See [the states](../understanding/pure-fsm-and-polyline-following.md#the-states).
* **`GoalPose`:** where the robot is going, after the alliance flip.
* **`DistanceToGoalMeters`:** straight-line distance to the goal.
* **`CrossTrackErrorMeters`:** how far the robot is from the planned line.

At `MID` and above:

* **`CurrentPose`:** the robot's pose. It updates only while a path runs.
* **`CommandedVxMps`, `CommandedVyMps`, `CommandedOmegaRadPerSec`:** the speeds YAPL asked for, field-relative.
* **`TotalReplans`, `AvgReplanMicros`:** used by [`DynamicPathFollower`](../../api-reference/java-reference/nav/dynamic-path-follower.md). `MotionController` always sends 0.

At `HIGH`, under `YAPL/Tuning/`, you can change these while a path runs or between runs. A value you change stays for the next paths too:

* `MaxLinearMps`
* `MaxLinearAccelMps2`
* `MaxAngularRadPerSec`
* `PositionToleranceMeters`
* `HeadingToleranceRad`
* `TerminalHandoffRadiusMeters`
* `StallTimeoutSeconds`

Each new path starts from the values in your code again. Copy the numbers you like into your `MotionConstraints`.

## Driver Station Tap-to-Go keys

When using [`TouchGoalSubscriber`](../../api-reference/java-reference/telemetry/touch-goal-subscriber.md) with YAPL Studio's **Tap-to-Go (DS)** mode (`ws://<robot>:5810/nt/yapl-touch`), goals arrive under `/YAPL/TouchGoal/`:

* **`x`**, **`y`**, **`headingDeg`:** physical field target pose (meters and degrees, not alliance-flipped).
* **`seqNum`:** monotonic integer counter incremented on each **Send Goal** press. Repeated or decreasing values are ignored.
* **`cancelSeq`:** monotonic integer counter incremented on each **Cancel / Stop** press. Always takes priority over `seqNum`.
* **`ackSeq`**, **`ackCancelSeq`**, **`status`**, **`coordinateSystem`:** robot acknowledgement counters (boot-synced to any pre-existing NT4 counters on startup so stale retained goals never fire), last `PollStatus`, and active `FieldCoordinateSystem` (`CENTER_RED` or `BLUE_WALL`).

## Troubleshooting

### The robot drives the wrong way

* **It is fine until the robot turns, then it drives off sideways.** Your [`DriveInterface`](../../api-reference/java-reference/core/drive-interface.md) uses robot-relative speeds. YAPL needs field-relative ones, [both ways](../tutorials/first-auto-path/step-1-drive-interface.md).
* **It is right on Blue and wrong on Red.** Check the flip mode and the field size in your [`AllianceFlipper`](../understanding/alliance-flipping-and-inflation.md).

### The path does not start

* **The state is `NO_PATH`.** The start or goal is inside a blocked cell, or there is no gap wide enough. Remember that inflation makes walls bigger.
* **The state stays `IDLE`.** The command never ran. Check that the scheduler runs every loop and the robot is enabled.

### The robot stops early

* **The state is `STALLED`.** The robot got no closer for `stallTimeoutSeconds`. It may be touching something, or [an opponent is right on the path](../how-to/avoid-dynamic-obstacles-cbf.md#mark-a-parked-robot-on-the-map).
* **An imported path ends before the last point.** A path that ends at speed stops when its time is up. Lower its top speed, so the robot can keep up.

### There is no telemetry

* **There is no `YAPL` table.** Check that you called `withTelemetry(...)`, and that `updateTelemetry()` runs every loop.
* **There is no `Tuning` table.** The verbosity must be `HIGH`.

### The build fails

See the fixes in [Install YAPL](../tutorials/install-yapl.md).
