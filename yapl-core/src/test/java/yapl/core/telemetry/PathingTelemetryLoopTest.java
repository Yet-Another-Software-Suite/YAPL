// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.telemetry;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import yapl.core.AllianceFlipper;
import yapl.core.MotionConstraints;
import yapl.core.MotionController;
import yapl.core.MotionController.MotionState;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.DynamicPathFollower;
import yapl.core.nav.NavGrid;
import yapl.core.safety.CbfObstacleFilter;

class PathingTelemetryLoopTest {
  private static MotionController createController() {
    NavGrid grid = new NavGrid(16.54, 8.07, 0.25);
    return new MotionController(
        new BitSetThetaStarPathfinder(grid),
        PolylineFollower.defaultSwerve(),
        PolarDriveToPose.defaultSwerve(),
        CbfObstacleFilter.defaultFilter(),
        new AllianceFlipper(16.54, 8.07, AllianceFlipper.FlipMode.ROTATIONAL_180),
        () -> false);
  }

  @Test
  void yaplMotionControllerWithTelemetryUpdatesNt4AndAppliesHighVerbosityLiveTuning() {
    String tableName = "YAPL_Test_High_" + System.nanoTime();
    MotionController controller =
        createController().withTelemetry(tableName, TelemetryVerbosity.HIGH);

    controller.startPathfindToPose(
        new Pose2d(1.0, 2.0, new Rotation2d()),
        new ChassisVelocities(0.0, 0.0, 0.0),
        new Pose2d(6.0, 2.0, new Rotation2d()),
        MotionConstraints.defaultSwerve());
    controller.update(new Pose2d(1.5, 2.0, new Rotation2d()), 0.02);
    controller.updateTelemetry();

    NetworkTable table = NetworkTableInstance.getDefault().getTable(tableName);
    assertEquals(MotionState.FOLLOWING_POLYLINE.name(), table.getEntry("State").getString(""));
    assertEquals(4.5, table.getEntry("DistanceToGoalMeters").getDouble(-1.0), 1e-6);

    // Live-tune maxLinearMps over NT4 and verify updateTelemetry() applies it
    table.getSubTable("Tuning").getEntry("MaxLinearMps").setDouble(3.25);
    controller.updateTelemetry();
    assertEquals(3.25, controller.getActiveConstraints().maxLinearMps(), 1e-6);

    controller.getTelemetry().orElseThrow().close();
  }

  @Test
  void liveTunedValueIsKeptWhenTheNextPathStarts() {
    String tableName = "YAPL_Test_Keep_" + System.nanoTime();
    MotionController controller =
        createController().withTelemetry(tableName, TelemetryVerbosity.HIGH);
    NetworkTable tuning =
        NetworkTableInstance.getDefault().getTable(tableName).getSubTable("Tuning");

    // Tuned between runs, before the next path command starts.
    tuning.getEntry("MaxLinearMps").setDouble(2.5);
    controller.startPathfindToPose(
        new Pose2d(1.0, 2.0, new Rotation2d()),
        new ChassisVelocities(0.0, 0.0, 0.0),
        new Pose2d(6.0, 2.0, new Rotation2d()),
        MotionConstraints.defaultSwerve());

    assertEquals(2.5, controller.getActiveConstraints().maxLinearMps(), 1e-9);
    assertEquals(2.5, tuning.getEntry("MaxLinearMps").getDouble(-1.0), 1e-9);
    // Values nobody changed still come from the command.
    assertEquals(
        MotionConstraints.defaultSwerve().maxLinearAccelMps2(),
        controller.getActiveConstraints().maxLinearAccelMps2(),
        1e-9);

    // And the next run after that keeps it too.
    controller.cancel();
    controller.startPathfindToPose(
        new Pose2d(1.0, 2.0, new Rotation2d()),
        new ChassisVelocities(0.0, 0.0, 0.0),
        new Pose2d(6.0, 2.0, new Rotation2d()),
        MotionConstraints.defaultSwerve());
    assertEquals(2.5, controller.getActiveConstraints().maxLinearMps(), 1e-9);

    controller.getTelemetry().orElseThrow().close();
  }

  @Test
  void lowVerbosityTelemetryIgnoresLiveTuningOverrides() {
    String tableName = "YAPL_Test_Low_" + System.nanoTime();
    MotionController controller =
        createController().withTelemetry(tableName, TelemetryVerbosity.LOW);

    controller.startDriveToPose(
        new Pose2d(1.0, 2.0, new Rotation2d()),
        new Pose2d(1.5, 2.0, new Rotation2d()),
        MotionConstraints.defaultSwerve());
    NetworkTableInstance.getDefault()
        .getTable(tableName)
        .getSubTable("Tuning")
        .getEntry("MaxLinearMps")
        .setDouble(1.25);
    controller.updateTelemetry();

    assertEquals(
        MotionConstraints.defaultSwerve().maxLinearMps(),
        controller.getActiveConstraints().maxLinearMps(),
        1e-6);
    controller.getTelemetry().orElseThrow().close();
  }

  @Test
  void dynamicPathFollowerWithTelemetryPublishesStateAndReplansOnUpdateTelemetry() {
    String tableName = "YAPL_Test_DPF_" + System.nanoTime();
    NavGrid grid = new NavGrid(16.54, 8.07, 0.25);
    DynamicPathFollower follower =
        new DynamicPathFollower(grid).withTelemetry(tableName, TelemetryVerbosity.MID);

    follower.computeVelocity(
        new Translation2d(1.0, 2.0), new Translation2d(8.0, 2.0), List.of(), 0.02, false);
    follower.updateTelemetry();

    NetworkTable table = NetworkTableInstance.getDefault().getTable(tableName);
    assertEquals(MotionState.FOLLOWING_POLYLINE.name(), table.getEntry("State").getString(""));
    assertTrue(table.getEntry("TotalReplans").getInteger(0) >= 1);
    follower.getTelemetry().orElseThrow().close();
  }

  @Test
  void legacyYaplTelemetryPublishRemainsBackwardsCompatible() {
    String tableName = "YAPL_Test_Legacy_" + System.nanoTime();
    try (PathingTelemetry telemetry = new PathingTelemetry(tableName)) {
      assertEquals(TelemetryVerbosity.LOW, telemetry.getVerbosity());
      telemetry.publish(MotionState.ARRIVED, new Pose2d(2.0, 3.0, new Rotation2d()), 0.01, 0.005);
      NetworkTable table = NetworkTableInstance.getDefault().getTable(tableName);
      assertEquals(MotionState.ARRIVED.name(), table.getEntry("State").getString(""));
      assertEquals(0.01, table.getEntry("DistanceToGoalMeters").getDouble(-1.0), 1e-6);
    }
  }
}
