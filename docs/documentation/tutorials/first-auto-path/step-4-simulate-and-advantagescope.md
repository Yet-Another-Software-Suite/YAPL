---
icon: chart-line
---

# Step 4: Simulate & View in AdvantageScope

**Goal:** Watch your robot follow the planned polyline in simulation and log every tick to WPILib DataLog for AdvantageScope replay.

{% stepper %}
{% step %}
### Attach `YaplTelemetry`

Create one `YaplTelemetry` instance and call `publish(...)` inside your periodic loop:

```java
import yapl.core.telemetry.YaplTelemetry;

YaplTelemetry telemetry = new YaplTelemetry(DataLogManager.getLog(), "YAPL");

// Inside drivePeriodic():
telemetry.publish(
    controller.getState(),
    currentGoalPose,
    remainingDistanceMeters,
    polylineFollower.getLastCrossTrackErrorMeters()
);
```
{% endstep %}

{% step %}
### Open the `.wpilog` or live NT4 stream in AdvantageScope

1. Launch your simulation with `.\gradlew.bat simulateJava`.
2. Open **AdvantageScope** and add a **2D Field** (or **3D Field**) tab.
3. Drag your robot's `Pose2d` and `YAPL/GoalPose` onto the field, and plot `YAPL/CrossTrackErrorMeters` and `YAPL/DistanceToGoalMeters` on a Line Graph.
{% endstep %}

{% step %}
### Check your tuning

* **Robot oscillates side-to-side on straightaways?** Lower the cross-track PID `kP` or increase `terminalHandoffRadiusMeters` slightly (e.g. `0.80 m`).
* **Robot slows down too early before the goal?** Increase `maxLinearAccelMps2` or tighten `terminalHandoffRadiusMeters` to `0.55 m`.
{% endstep %}
{% endstepper %}

## Check it

Open AdvantageScope, connect to the running simulation, and confirm `YAPL/GoalPose` appears on the 2D field while `YAPL/State` transitions to `ARRIVED`.

## If it did not work

* **No `YAPL/` topics in AdvantageScope:** Verify `telemetry.publish(...)` is called every 20 ms inside `robotPeriodic()`.
* **Robot stalls before reaching the goal:** Increase `stallTimeoutSeconds` in `MotionConstraints` or check for an obstacle blocking the final pose.

## The complete file

{% code title="first/robot/AutoPathSetup.java" %}
```java
package first.robot;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.AllianceFlipper;
import yapl.core.AllianceFlipper.FlipMode;
import yapl.core.DriveInterface;
import yapl.core.MotionConstraints;
import yapl.core.YaplMotionController;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.safety.CbfObstacleFilter;

public final class AutoPathSetup {
  private AutoPathSetup() {}

  public static YaplMotionController createController() {
    NavGrid grid = new NavGrid(16.54, 8.21, 0.25);
    grid.addStaticRect(4.2, 3.3, 5.2, 4.9, 0.45);
    return new YaplMotionController(
        new BitSetThetaStarPathfinder(grid),
        PolylineFollower.defaultSwerve(),
        PolarDriveToPose.defaultSwerve(),
        CbfObstacleFilter.defaultFilter(),
        new AllianceFlipper(16.54, 8.21, FlipMode.ROTATIONAL_180),
        () -> false);
  }

  public static DriveInterface createStubDrive(Pose2d[] poseRef) {
    return new DriveInterface(
        () -> poseRef[0],
        ChassisVelocities::new,
        speeds ->
            poseRef[0] =
                new Pose2d(
                    poseRef[0].getX() + speeds.vx * 0.02,
                    poseRef[0].getY() + speeds.vy * 0.02,
                    poseRef[0].getRotation().plus(Rotation2d.fromRadians(speeds.omega * 0.02))));
  }

  public static MotionConstraints defaultLimits() {
    return MotionConstraints.defaultSwerve();
  }
}
```
{% endcode %}
