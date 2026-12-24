// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.MotionController.MotionState;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.safety.CbfObstacleFilter;
import yapl.core.trajectory.AutoPath;
import yapl.core.trajectory.PathImporter;

/** A robot that is held up on a trajectory must stay on it, not cut across to the final pose. */
class TrajectoryHandoffTest {
  private static final double DT = 0.02;

  /** Around three sides of a box that covers x = 2 to 4 and y = 2.1 to 3.9. */
  private static final AutoPath AROUND_BOX =
      PathImporter.fromWaypoints(
          "aroundBox", List.of(pose(1, 3), pose(1, 1), pose(5, 1), pose(5, 3)), 3.0);

  private static Pose2d pose(double x, double y) {
    return new Pose2d(x, y, new Rotation2d());
  }

  private static MotionConstraints constraints(double handoffRadius, double stallTimeout) {
    return new MotionConstraints(
        3.0,
        3.0,
        Math.toRadians(360),
        Math.toRadians(720),
        0.04,
        Math.toRadians(2.5),
        handoffRadius,
        stallTimeout);
  }

  /** What happened on one simulated run. */
  private record Run(
      MotionState end, double seconds, double handoffDistance, double boxClearance, Pose2d pose) {}

  /** Drives a robot that lags its commands by 0.15 s and cannot move from holdFrom to holdTo. */
  private static Run drive(
      AutoPath path, MotionConstraints constraints, double holdFrom, double holdTo) {
    MotionController controller =
        new MotionController(
            new BitSetThetaStarPathfinder(new NavGrid(16.541, 8.069, 0.2)),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            new AllianceFlipper(16.541, 8.069, AllianceFlipper.FlipMode.ROTATIONAL_180),
            () -> false);
    Pose2d goal = path.waypoints().get(path.waypoints().size() - 1);
    Pose2d robot = path.waypoints().get(0);
    controller.startFollowTrajectory(robot, path, constraints);
    double k = DT / (0.15 + DT);
    double vx = 0;
    double vy = 0;
    double t = 0;
    double handoffDistance = Double.NaN;
    double clearance = Double.POSITIVE_INFINITY;
    while (!controller.isFinished() && t < 60) {
      MotionState before = controller.getState();
      ChassisVelocities cmd = controller.update(robot, DT);
      if (before != controller.getState() && controller.getState() == MotionState.CLOSE_IN_ALIGN) {
        handoffDistance = robot.getTranslation().getDistance(goal.getTranslation());
      }
      boolean held = t >= holdFrom && t < holdTo;
      vx = held ? 0 : vx + (cmd.vx - vx) * k;
      vy = held ? 0 : vy + (cmd.vy - vy) * k;
      robot = pose(robot.getX() + vx * DT, robot.getY() + vy * DT);
      double boxX = Math.max(Math.abs(robot.getX() - 3) - 1, 0);
      double boxY = Math.max(Math.abs(robot.getY() - 3) - 0.9, 0);
      clearance = Math.min(clearance, Math.hypot(boxX, boxY));
      t += DT;
    }
    return new Run(controller.getState(), t, handoffDistance, clearance, robot);
  }

  @ParameterizedTest
  @CsvSource({"0, 0", "0, 1", "0, 4.5", "1, 4", "2, 5.5"})
  void heldRobotGoesAroundTheBoxAndHandsOffNearTheGoal(double holdFrom, double holdTo) {
    Run run = drive(AROUND_BOX, constraints(1.0, 5.0), holdFrom, holdTo);
    assertEquals(MotionState.ARRIVED, run.end());
    assertTrue(run.handoffDistance() <= 1.0, "handed off " + run.handoffDistance() + "m away");
    assertTrue(run.boxClearance() > 0.3, "came within " + run.boxClearance() + "m of the box");
    assertEquals(5.0, run.pose().getX(), 0.05);
    assertEquals(3.0, run.pose().getY(), 0.05);
  }

  @ParameterizedTest
  @ValueSource(doubles = {0.0, 0.2, 2.0})
  void handsOffWithinTheConfiguredRadius(double radius) {
    Run run = drive(AROUND_BOX, constraints(radius, 5.0), 0, 0);
    assertEquals(MotionState.ARRIVED, run.end());
    // A radius below the position tolerance uses the tolerance.
    assertTrue(run.handoffDistance() <= Math.max(radius, 0.04), "at " + run.handoffDistance());
  }

  @ParameterizedTest
  @ValueSource(doubles = {0.2, 1.0})
  void robotThatIsStuckForGoodReportsStalled(double radius) {
    Run run = drive(AROUND_BOX, constraints(radius, 2.0), 1.0, 1000);
    assertEquals(MotionState.STALLED, run.end());
    assertTrue(run.seconds() < 5.0, "took " + run.seconds() + "s to notice");
  }

  @ParameterizedTest
  @ValueSource(doubles = {1.0, 0.5})
  void stallTimerStartsFreshAtTheHandoff(double stallTimeout) {
    AutoPath outAndBack =
        PathImporter.fromWaypoints("outAndBack", List.of(pose(1, 1), pose(6, 1), pose(1, 1)), 3.0);
    double total = outAndBack.totalTimeSeconds();
    for (double back = 0; back <= 2.0; back += 0.25) {
      double release = total - back;
      Run run =
          drive(outAndBack, constraints(1.0, stallTimeout), release - 0.6 * stallTimeout, release);
      assertEquals(MotionState.ARRIVED, run.end(), "released at " + release);
    }
  }

  @Test
  void robotThatKeepsUpFinishesOnTime() {
    Run run = drive(AROUND_BOX, constraints(1.0, 5.0), 0, 0);
    assertTrue(
        run.seconds() < AROUND_BOX.totalTimeSeconds() + 1.0,
        run.seconds() + "s for a " + AROUND_BOX.totalTimeSeconds() + "s path");
  }
}
