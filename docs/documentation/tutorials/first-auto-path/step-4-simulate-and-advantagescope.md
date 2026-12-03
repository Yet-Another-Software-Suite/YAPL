# Step 4: Simulate & View in AdvantageScope

Before touching a real robot battery, verify your entire YAPL path in desktop simulation and inspect every signal in **AdvantageScope**.

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL supports legacy `BLUE_WALL` (2026 REBUILT testing) alongside WPILib 2027 SystemCore `CENTER_RED` via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (`NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## Key terms

* **[`YaplTelemetry`](../../../api-reference/packages/yapl-core-telemetry.md):** Built-in logger publishing robot state, active goal, cross-track error, and `MotionState` to **NT4** (NetworkTables 4) and optionally to a `.wpilog` file.
* **Cross-track error:** Perpendicular distance (in meters) between the robot's current position and the planned polyline segment.
* **`MotionState`:** Current state of `YaplMotionController`'s finite state machine (`IDLE`, `FOLLOWING_POLYLINE`, `CLOSE_IN_ALIGN`, `FINISHED`, `FAULT`).

{% stepper %}
{% step %}
### Publish YAPL telemetry every 20 ms

Create one `YaplTelemetryLoop` helper and call `telemetryLoop.update(...)` inside `robotPeriodic()` in `first.robot.Robot`:

```java
package first.robot;

import org.wpilib.math.geometry.Pose2d;
import yapl.core.YaplMotionController;
import yapl.core.telemetry.YaplTelemetry;

public final class YaplTelemetryLoop implements AutoCloseable {
  private final YaplTelemetry telemetry = new YaplTelemetry("YAPL");

  public void update(YaplMotionController controller, Pose2d currentPose) {
    telemetry.publish(
        currentPose,
        controller.getActiveGoal(),
        controller.getState(),
        controller.getLastCrossTrackErrorMeters());
  }

  @Override
  public void close() {
    telemetry.close();
  }
}
```

Wire it into `first.robot.Robot`:

```java
// Fragment inside first.robot.Robot
private final YaplTelemetryLoop telemetryLoop = new YaplTelemetryLoop();

@Override
public void robotPeriodic() {
  telemetryLoop.update(controller, drive.getPose());
}
```

**Check it:** Launch desktop simulation (`./gradlew simulateJava`), switch Driver Station to **Autonomous**, click **Enable**, and confirm the `YAPL` table appears in NetworkTables.
{% endstep %}

{% step %}
### Inspect the run in AdvantageScope

Open **AdvantageScope**, connect to `localhost` (NT4), open the **2D Field** (or **3D Field**) tab, and drag:

* Your swerve's `Pose2d` onto the field.
* `YAPL/ActiveGoal` onto the field as a ghost robot.
* `YAPL/CrossTrackErrorMeters` and `YAPL/State` onto a **Line Graph** tab.

**Check it:** Confirm all four behaviors:

* The robot clears the static obstacle from [Controller and NavGrid](step-2-controller-and-navgrid.md).
* `YAPL/State` transitions smoothly from `FOLLOWING_POLYLINE` to `CLOSE_IN_ALIGN` to `FINISHED`.
* `YAPL/CrossTrackErrorMeters` stays under `0.10 m` in desktop sim.
* Switching Driver Station to **Red 1** flips the path cleanly to the Red side.
{% endstep %}
{% endstepper %}

## Troubleshooting

* **AdvantageScope shows no `YAPL` table:** Call `telemetryLoop.update(...)` every 20 ms in `robotPeriodic()` and connect AdvantageScope to `127.0.0.1` (NT4).
* **Robot oscillates near the goal pose:** Start with [`PolarDriveToPose`](../../../api-reference/packages/yapl-core-control.md)`.defaultSwerve()` and `0.05 m` / `3 deg` tolerances before tightening.
* **Path stays on the Blue side on Red alliance:** Switch the Sim GUI Driver Station dropdown to **Red 1** before enabling Autonomous.

## Read more

* [Use YAPL Studio](../../how-to/use-yapl-studio.md)
* [Import Exported Paths](../../how-to/import-external-paths.md)
* [Avoid Dynamic Opponents with CBF](../../how-to/avoid-dynamic-obstacles-cbf.md)
* [WPILib 2027 Coordinate System](../../understanding/coordinate-systems-2027.md)
