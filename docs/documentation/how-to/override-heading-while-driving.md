---
icon: crosshairs
description: >-
  Aim your swerve chassis toward a scoring target or game piece while YAPL drives the
  translation path using setRotationOverride.
---

# How do I aim while driving with rotation overrides?

On a swerve drivetrain, translation (X and Y) and rotation (heading) are independent. You can let YAPL drive around obstacles while your vision system or shooter solver overrides the chassis spin rate (`omega`) to stay locked onto a target.

## Key Terms on This Page

* **Rotation override (`Supplier<OptionalDouble>`):** A callback returning an optional angular velocity in **radians per second** (`OptionalDouble.of(omegaRadPerSec)`). Return `OptionalDouble.empty()` to hand heading control back to YAPL's planned goal heading.
* **[`PolarDriveToPose`](../../api-reference/java-reference/control/README.md):** YAPL's close-in arrival controller. `isArrived()` automatically respects an active rotation override so the robot does not hang waiting for the original path heading while you are actively aiming elsewhere.

{% stepper %}
{% step %}
### Register a rotation override supplier

Pass a `Supplier<OptionalDouble>` into [`MotionController.setRotationOverride(...)`](../../api-reference/java-reference/core/README.md):

```java
import java.util.OptionalDouble;
import org.wpilib.math.controller.PIDController;
import yapl.core.MotionController;

PIDController aimPid = new PIDController(4.5, 0.0, 0.15);
aimPid.enableContinuousInput(-Math.PI, Math.PI);

controller.setRotationOverride(
    () -> {
      if (!visionHasTarget.getAsBoolean()) {
        return OptionalDouble.empty(); // fall back to YAPL path heading
      }
      double omegaRadPerSec =
          aimPid.calculate(swerve.getPose().getRotation().getRadians(), targetAngleRad.getAsDouble());
      return OptionalDouble.of(omegaRadPerSec);
    });
```

**Check it:** Enable a target lock in simulation while running [`PathingCommands.pathfindToPose(...)`](../../api-reference/java-reference/commands/pathing-commands.md). The robot follows the exact same X/Y path around obstacles while smoothly rotating to face the target.
{% endstep %}

{% step %}
### Clear the override when aiming finishes

Call `controller.clearRotationOverride()` (or return `OptionalDouble.empty()`) as soon as your shot finishes so YAPL resumes aligning to the goal pose's final heading.

**Check it:** Confirm that once cleared, the robot rotates smoothly to `activeGoal.getRotation()` and transitions to `MotionState.FINISHED`.
{% endstep %}
{% endstepper %}

## Troubleshooting

| Symptom | Likely Cause | Fix |
| --- | --- | --- |
| Robot spins the long way around when crossing +/- 180 deg | Aiming `PIDController` does not have continuous input enabled | Call `aimPid.enableContinuousInput(-Math.PI, Math.PI)`. |
| Robot spins too fast and skids while translating | Unclamped `omegaRadPerSec` exceeds drivetrain angular limits | Clamp your override output with `Math.clamp(omega, -maxOmega, maxOmega)` or pass velocities through [`CoupledSwerveAccelLimiter`](coupled-accel-and-path-cache.md). |

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `AutoPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
