---
icon: crosshairs
description: Face a target while YAPL drives the path.
---

# How do I aim while driving with rotation overrides?

A swerve drive can move one way and face another. YAPL can drive the path while your own code turns the robot, for example to keep a shooter pointed at a goal.

You give [`MotionController`](../../api-reference/java-reference/core/motion-controller.md) a **rotation override**. It is a function that returns the spin you want, in radians per second. When it returns `OptionalDouble.empty()`, YAPL turns the robot to the path's own heading.

## The complete file

```java
package first.robot;

import java.util.OptionalDouble;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.wpilib.math.controller.PIDController;
import yapl.core.DriveInterface;
import yapl.core.MotionController;

public final class AimWhileDriving {
  private final MotionController controller;
  private final DriveInterface drive;

  // Placeholder gains: tune these on your robot.
  private final PIDController aimPid = new PIDController(4.5, 0.0, 0.15);

  public AimWhileDriving(MotionController controller, DriveInterface drive) {
    this.controller = controller;
    this.drive = drive;
    aimPid.enableContinuousInput(-Math.PI, Math.PI);
  }

  /** Turns toward a field heading, in radians, whenever hasTarget is true. */
  public void start(BooleanSupplier hasTarget, DoubleSupplier targetHeadingRad) {
    controller.setRotationOverride(
        () -> {
          if (!hasTarget.getAsBoolean()) {
            return OptionalDouble.empty();
          }
          double heading = drive.poseSupplier().get().getRotation().getRadians();
          return OptionalDouble.of(aimPid.calculate(heading, targetHeadingRad.getAsDouble()));
        });
  }

  /** Gives heading control back to YAPL. */
  public void stop() {
    controller.clearRotationOverride();
  }
}
```

{% stepper %}
{% step %}
### Turn aiming on

Call `start(...)` once, before or during a path. Give it a check for "I can see the target", and the field heading to face, in radians.

**Check it:** in simulation, run a path with the target set. The robot takes the same route, but faces the target.
{% endstep %}

{% step %}
### Turn aiming off

Call `stop()` when the shot is done. If the path is still running, the robot turns to the goal heading before it finishes.

**Check it:** `YAPL/State` reaches `ARRIVED`, and the robot faces the goal heading.
{% endstep %}
{% endstepper %}

While aiming is on, the robot can arrive without facing the goal heading. It is where you asked it to be, but it is still looking at your target.

## If it does not work

* **The robot spins the long way around:** `enableContinuousInput(-Math.PI, Math.PI)` is missing. It tells the PID that -180 and 180 degrees are the same.
* **The robot turns too slowly:** YAPL limits the spin to `maxAngularRadPerSec`. Raise it in your [`MotionConstraints`](../../api-reference/java-reference/core/motion-constraints.md).
* **The robot shakes around the target:** lower the first number in the `PIDController`.
* **The robot keeps aiming on the next path:** the override stays on until you call `stop()`.
