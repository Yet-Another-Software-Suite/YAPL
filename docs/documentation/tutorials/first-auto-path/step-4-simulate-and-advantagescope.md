---
icon: chart-line
description: >-
  Run your first YAPL autonomous path in desktop simulation and verify Pose2d, polyline
  waypoints, cross-track error, and MotionState in AdvantageScope.
---

# Step 4: Simulate & View in AdvantageScope

Before touching a real robot battery, verify your entire YAPL path in desktop simulation and inspect every signal in **AdvantageScope**.

## Key Terms on This Page

* **[`YaplTelemetry`](../../../api-reference/packages/yapl-core-telemetry.md):** YAPL's built-in logger that publishes robot state, active goal, cross-track error, and `MotionState` to **NT4** (NetworkTables 4) and optionally to a WPILib **DataLog** (`.wpilog`) file.
* **Cross-track error:** Perpendicular distance (in meters) between the robot's current position and the planned polyline segment.
* **`MotionState`:** The current state of [`YaplMotionController`](../../../api-reference/packages/yapl-core.md)'s finite state machine (`IDLE`, `FOLLOWING_POLYLINE`, `CLOSE_IN_ALIGN`, `FINISHED`, `FAULT`).

{% stepper %}
{% step %}
### Publish YAPL telemetry every 20 ms

Create one [`YaplTelemetry`](../../../api-reference/packages/yapl-core-telemetry.md) instance at robot startup and call `telemetry.publish(...)` inside your periodic loop:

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

**Check it:** Launch desktop simulation (`./gradlew simulateJava`), switch Driver Station to **Autonomous -> Enable**, and confirm the `YAPL` table appears in NetworkTables.
{% endstep %}

{% step %}
### Inspect the run in AdvantageScope

Open **AdvantageScope**, connect to `localhost` (NT4), open the **2D Field** (or **3D Field**) tab, and drag:

* Your swerve's `Pose2d` onto the field.
* `YAPL/ActiveGoal` onto the field as a ghost robot.
* `YAPL/CrossTrackErrorMeters` and `YAPL/State` onto a **Line Graph** tab.

**Check it:** Confirm all four behaviors:
1. The robot steers cleanly around the static obstacle you added in Step 2.
2. `YAPL/State` transitions smoothly from `FOLLOWING_POLYLINE` -> `CLOSE_IN_ALIGN` -> `FINISHED`.
3. `YAPL/CrossTrackErrorMeters` stays small (typically `< 0.10 m` in desktop sim).
4. Switching Driver Station from **Blue 1** to **Red 1** automatically flips the path to the Red side of the field.
{% endstep %}
{% endstepper %}

## Troubleshooting

| Symptom | Likely Cause | Fix |
| --- | --- | --- |
| AdvantageScope shows no `YAPL` table | `telemetry.publish(...)` is not called in `robotPeriodic()` or NT4 server is not connected | Call `telemetryLoop.update(...)` every 20 ms and connect AdvantageScope to `127.0.0.1` (NT4). |
| Robot oscillates near the goal pose | [`PolarDriveToPose`](../../../api-reference/packages/yapl-core-control.md) gain is too aggressive or tolerances are too tight | Start with [`PolarDriveToPose.defaultSwerve()`](../../../api-reference/packages/yapl-core-control.md) and `0.05 m` / `3 deg` tolerances before tightening. |
| Path stays on the Blue side when Red alliance is selected | `DriverStation.getAlliance()` was not set to Red before starting the command | Switch the Sim GUI Driver Station dropdown to **Red 1** before enabling Autonomous. |

## Read More

Now that your first simulated auto path works end-to-end, explore:

* [How do I import exported paths into YAPL?](../../how-to/import-external-paths.md)
* [How do I avoid dynamic opponents with CBF?](../../how-to/avoid-dynamic-obstacles-cbf.md)
* [How the Pure-FSM & Polyline Follower Work](../../understanding/pure-fsm-and-polyline-following.md)

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
