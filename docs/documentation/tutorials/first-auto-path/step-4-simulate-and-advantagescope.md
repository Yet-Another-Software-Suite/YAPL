---
icon: chart-line
description: Watch the path in simulation, tune it, and get ready for the real robot.
---

# Step 4: Simulate & View in AdvantageScope

Time to watch it drive. Everything here happens on your computer, until the last step.

## Words on this page

* **NetworkTables (NT4):** how the robot sends live values to your laptop.
* **`State`:** what the controller is doing right now, such as `FOLLOWING_POLYLINE` or `ARRIVED`.
* **Cross-track error:** how far the robot is from the planned line, in meters.

{% stepper %}
{% step %}
### Start the simulation

1. Open the command palette with <kbd>Ctrl+Shift+P</kbd> and run **WPILib: Simulate Robot Code**. If you are asked which extensions to run, tick **Sim GUI**.
2. Open AdvantageScope and choose **File -> Connect to Simulator -> Default**.
3. Add a **2D Field** tab, and drag `YAPL/CurrentPose` and `YAPL/GoalPose` onto it.

**Check it:** the `YAPL` table is in the sidebar, and `YAPL/State` reads `IDLE`.

If it is not there:

* **There is no `YAPL` table:** check that `robotPeriodic()` calls `controller.updateTelemetry()`.
* **AdvantageScope says it is not connected:** the simulation has to be running first. Look for an error in the VS Code terminal.
{% endstep %}

{% step %}
### Run the auto

1. In the Sim GUI, pick the `FirstPathAuto` op mode.
2. Press **Autonomous** in **Robot State** to enable it.

**Check it:** the robot goes around the wall and stops at `x` 1.3, `y` 0, facing 90 degrees. It takes about 5 seconds. `YAPL/State` goes from `FOLLOWING_POLYLINE` to `CLOSE_IN_ALIGN`, then `ARRIVED`.

If it does something else:

* **Nothing moves, and the state stays `IDLE`:** check that `robotPeriodic()` calls `Scheduler.getDefault().run()` and that you picked the op mode.
* **The robot is drawn in the wrong place on the field:** set the coordinate system of the field view to `Center/Red`. See [AdvantageScope coordinate systems](https://docs.advantagescope.org/more-features/coordinate-systems/).
* **The state is `NO_PATH`:** the start or the goal is inside a wall on the map. Remember that inflation makes walls bigger.
* **The robot never moves, and the state turns to `STALLED` after 5 seconds:** `robotPeriodic()` is not calling `drive.updateInputs()`.

The start pose is in the code, so restart the simulation before each run.
{% endstep %}

{% step %}
### Change a speed while it drives

[`TelemetryVerbosity.HIGH`](../../../api-reference/java-reference/telemetry/telemetry-verbosity.md) lets you change limits without a rebuild.

1. In AdvantageScope, click the slider icon next to the search bar. It turns purple, which means you can edit values.
2. Start the auto. While the robot is driving, change `YAPL/Tuning/MaxLinearMps` from `1.5` to `0.8`.

**Check it:** the robot slows down right away.

If it does not:

* **The value jumps back to `1.5`:** each new path starts from the limits in your code. Change it during the run. When you find a number you like, put it in `RobotPaths`.
* **There is no `Tuning` table:** the controller was not built with `TelemetryVerbosity.HIGH`.
{% endstep %}

{% step %}
### Move to your real drivetrain

Do this once your swerve drives well with the joysticks and its pose on the field is right.

In your own drive class, build the `DriveInterface` from your swerve's methods. If they are field-relative, pass them straight in, as in step 1. If they are robot-relative, convert them:

```java
new DriveInterface(
    swerve::getPose,
    () -> swerve.getRobotRelativeVelocities().toFieldRelative(swerve.getPose().getRotation()),
    field -> swerve.driveRobotRelative(field.toRobotRelative(swerve.getPose().getRotation())))
```

The names here are examples. Use your own library's. Then delete `updateInputs()`, because your drivetrain tracks the real pose.

{% hint style="danger" %}
**Be ready to stop the robot.** Clear the area, and keep a hand on the Driver Station. **Enter** disables the robot. Keep the 1.5 m/s limit for the first runs.
{% endhint %}

Before you enable, set the robot's pose to where it really is. Choose a goal about 2 m away, with nothing in between.

**Check it:** start with the robot facing 90 degrees, not 0. It drives straight to the goal and stops.

If it does not:

* **It drives off sideways or in a curve:** the speeds are robot-relative. Convert them as shown above. Starting at 90 degrees makes this mistake easy to see.
* **It stops early and the state is `STALLED`:** it got no closer for 5 seconds. Check that nothing is touching it, and that the pose changes as it drives.
{% endstep %}
{% endstepper %}

## Where to go from here

* [Load your real field from a file](../../how-to/load-navgrid-json.md)
* [Avoid opponents](../../how-to/avoid-dynamic-obstacles-cbf.md)
* [Look up a telemetry key or a problem](../../reference/configuration-and-telemetry.md)
