---
icon: chart-line
description: >-
  Run your YAPL autonomous path in desktop simulation, call updateTelemetry() each loop,
  and inspect poses and live tuning in AdvantageScope.
---

# Step 4: Simulate & View in AdvantageScope

Before touching real hardware, run your robot in desktop simulation and watch [`YaplMotionController`](../../../api-reference/packages/yapl-core.md) drive around obstacles in **AdvantageScope**.

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL supports legacy `BLUE_WALL` (2026 REBUILT testing) alongside WPILib 2027 SystemCore `CENTER_RED` via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (`NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## Key terms on this page

* **[`updateTelemetry()`](../../../api-reference/packages/yapl-core-telemetry.md):** Single zero-argument call (just like YAMS's `arm.updateTelemetry()` and `drive.updateTelemetry()`) that publishes NT4 / `DataLog` values and applies `HIGH`-verbosity live tuning.
* **[`MotionState`](../../../api-reference/packages/yapl-core.md):** Current state of `YaplMotionController` (`IDLE`, `FOLLOWING_POLYLINE`, `FOLLOWING_TRAJECTORY`, `CLOSE_IN_ALIGN`, `ARRIVED`, `STALLED`, `NO_PATH`).
* **Cross-track error (`CrossTrackErrorMeters`):** Perpendicular distance in meters from the robot's current pose to the active path segment.

{% stepper %}
{% step %}
### Call `updateTelemetry()` once per loop

Because you already attached `.withTelemetry("YAPL", TelemetryVerbosity.HIGH)` in [Step 2](step-2-controller-and-navgrid.md), you only need one call in your periodic loop (just like YAMS):

{% tabs %}
{% tab title="Commands v3" %}
```java
package first.robot;

import org.wpilib.framework.TimedRobot;
import yapl.core.YaplMotionController;

public class Robot extends TimedRobot {
  private final YaplMotionController controller = YaplFactory.createController(() -> false);

  @Override
  public void robotPeriodic() {
    // Publishes NT4 / DataLog telemetry and applies HIGH-verbosity live tuning.
    controller.updateTelemetry();
  }
}
```
{% endtab %}

{% tab title="Commands v2" %}
```java
package first.robot.subsystems;

import org.wpilib.command2.SubsystemBase;
import yapl.core.YaplMotionController;

public class DriveSubsystem extends SubsystemBase {
  private final YaplMotionController controller;

  public DriveSubsystem(YaplMotionController controller) {
    this.controller = controller;
  }

  @Override
  public void periodic() {
    // Publishes NT4 / DataLog telemetry and applies HIGH-verbosity live tuning.
    controller.updateTelemetry();
  }
}
```
{% endtab %}
{% endtabs %}

**Check it:** Run `./gradlew compileJava` and verify it compiles with zero errors.
{% endstep %}

{% step %}
### Launch simulation and connect AdvantageScope

Start desktop simulation with `./gradlew simulateJava`, open **AdvantageScope**, and connect to `localhost` (`127.0.0.1`) over NT4.

Drag these keys onto a **2D Field** or **3D Field** tab:

* `YAPL/CurrentPose` (published at `MID` and `HIGH` verbosity)
* `YAPL/GoalPose`
* `YAPL/State`
* `YAPL/DistanceToGoalMeters` and `YAPL/CrossTrackErrorMeters`

**Check it:** Enable Autonomous in the Simulator GUI and watch `YAPL/State` move from `IDLE` to `FOLLOWING_POLYLINE`, then `CLOSE_IN_ALIGN`, and finally `ARRIVED`.
{% endstep %}

{% step %}
### Live-tune constraints in `HIGH` verbosity

With `TelemetryVerbosity.HIGH`, open the `YAPL/Tuning/` table in AdvantageScope or Elastic and change `MaxLinearMps` (for example from `4.5` to `2.5`). Because `updateTelemetry()` runs every loop, YAPL applies the new limit immediately without redeploying.

**Check it:** Re-run your autonomous path and confirm the robot cruises at the new lower speed ceiling.
{% endstep %}
{% endstepper %}

## Troubleshooting

* **Nothing appears under `YAPL/` in AdvantageScope:** Confirm you chained `.withTelemetry("YAPL", TelemetryVerbosity.HIGH)` on your controller and called `controller.updateTelemetry()` in `robotPeriodic()` (Commands v3) or `periodic()` (Commands v2).
* **`YAPL/State` jumps straight to `NO_PATH`:** Your start or goal pose sits inside an inflated obstacle cell in `navgrid.json`.
* **Live-tuned values don't take effect:** Check that verbosity is set to `TelemetryVerbosity.HIGH` (`LOW` and `MID` ignore `YAPL/Tuning/` overrides by design).
