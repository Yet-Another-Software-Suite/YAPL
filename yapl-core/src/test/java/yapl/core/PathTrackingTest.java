// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.MotionController.MotionState;
import yapl.core.control.PathSpeedLimits;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.safety.CbfObstacleFilter;
import yapl.core.trajectory.AutoPath;
import yapl.core.trajectory.PathImporter;
import yapl.core.trajectory.TrajectorySample;

/**
 * Drives a simulated robot whose velocity lags the command (like a real drivetrain) and checks that
 * YAPL keeps it near the route, brakes for corners and the goal, and ends where it should.
 */
class PathTrackingTest {
  private static final double DT = 0.02;

  /** The simulated drivetrain reaches a new velocity with this time constant, in seconds. */
  private static final double LAG_SECONDS = 0.15;

  private static final MotionConstraints CONSTRAINTS =
      new MotionConstraints(
          3.0, 3.0, Math.toRadians(360), Math.toRadians(720), 0.04, Math.toRadians(2.5), 1.0, 5.0);

  /** A robot whose field velocity moves toward the command with a first-order lag. */
  private static final class LaggyRobot {
    Pose2d pose;
    double vx;
    double vy;
    double omega;

    LaggyRobot(Pose2d start) {
      pose = start;
    }

    void step(ChassisVelocities cmd) {
      double k = DT / (LAG_SECONDS + DT);
      vx += (cmd.vx - vx) * k;
      vy += (cmd.vy - vy) * k;
      omega += (cmd.omega - omega) * k;
      pose =
          new Pose2d(
              pose.getX() + vx * DT,
              pose.getY() + vy * DT,
              new Rotation2d(pose.getRotation().getRadians() + omega * DT));
    }
  }

  private static MotionController controller(NavGrid grid) {
    return new MotionController(
        new BitSetThetaStarPathfinder(grid),
        PolylineFollower.defaultSwerve(),
        PolarDriveToPose.defaultSwerve(),
        CbfObstacleFilter.defaultFilter(),
        new AllianceFlipper(16.541, 8.069, AllianceFlipper.FlipMode.ROTATIONAL_180),
        () -> false);
  }

  @Test
  void cornerSpeedIsFullOnStraightsAndLowerForSharperTurns() {
    Translation2d a = new Translation2d(0, 0);
    Translation2d c = new Translation2d(2, 0);
    double straight = PathSpeedLimits.cornerSpeed(a, c, new Translation2d(4, 0), 3.0, 3.0);
    double gentle = PathSpeedLimits.cornerSpeed(a, c, new Translation2d(4, 1), 3.0, 3.0);
    double square = PathSpeedLimits.cornerSpeed(a, c, new Translation2d(2, 2), 3.0, 3.0);
    assertEquals(3.0, straight, 1e-9);
    assertTrue(gentle > square, "a sharper turn needs a lower speed");
    // sqrt(2 * 3 * 0.15) / (2 sin 45deg)
    assertEquals(Math.sqrt(0.9) / Math.sqrt(2.0), square, 1e-9);
  }

  @Test
  void polylineFollowerBrakesForASquareCornerAndStaysNearTheRoute() {
    PolylineFollower follower = PolylineFollower.defaultSwerve();
    List<Translation2d> route =
        List.of(new Translation2d(1, 1), new Translation2d(5, 1), new Translation2d(5, 5));
    follower.setPath(route, new Rotation2d(), new ChassisVelocities(0, 0, 0));
    LaggyRobot robot = new LaggyRobot(new Pose2d(1, 1, new Rotation2d()));

    double worstOvershoot = 0.0;
    for (int i = 0;
        i < 500 && follower.getRemainingDistanceMeters(robot.pose.getTranslation()) > 0.3;
        i++) {
      robot.step(follower.calculate(robot.pose, CONSTRAINTS, DT, null));
      worstOvershoot = Math.max(worstOvershoot, robot.pose.getX() - 5.0);
    }
    assertTrue(worstOvershoot < 0.3, "swung " + worstOvershoot + "m past the corner");
  }

  @Test
  void pathfindToPoseArrivesWithoutCirclingTheGoal() {
    NavGrid grid = new NavGrid(16.541, 8.069, 0.2);
    grid.addStaticRect(4.0, 3.4, 5.2, 4.6, 0.5);
    MotionController controller = controller(grid);
    LaggyRobot robot = new LaggyRobot(new Pose2d(2.2, 4.0, new Rotation2d()));
    Pose2d goal = new Pose2d(7.0, 4.0, new Rotation2d());
    controller.startPathfindToPose(robot.pose, new ChassisVelocities(0, 0, 0), goal, CONSTRAINTS);

    double furthestPastGoal = 0.0;
    int loops = 0;
    while (!controller.isFinished() && loops++ < 1000) {
      robot.step(controller.update(robot.pose, DT));
      furthestPastGoal = Math.max(furthestPastGoal, robot.pose.getX() - goal.getX());
    }
    assertEquals(MotionState.ARRIVED, controller.getState());
    assertTrue(loops * DT < 6.0, "took " + loops * DT + "s");
    assertTrue(furthestPastGoal < 0.15, "overshot the goal by " + furthestPastGoal + "m");
  }

  @Test
  void followTrajectoryEndsOnTheFinalPoseEvenWhenTheRobotFallsBehind() {
    MotionController controller = controller(new NavGrid(16.541, 8.069, 0.2));
    AutoPath path =
        PathImporter.fromWaypoints(
            "corner",
            List.of(
                new Pose2d(1, 1, new Rotation2d()),
                new Pose2d(4, 1, new Rotation2d()),
                new Pose2d(4, 4, Rotation2d.fromDegrees(90))),
            3.0);
    // A robot that can only reach a third of the commanded speed falls well behind the samples.
    LaggyRobot robot = new LaggyRobot(new Pose2d(1, 1, new Rotation2d()));
    controller.startFollowTrajectory(robot.pose, path, CONSTRAINTS);
    int loops = 0;
    while (!controller.isFinished() && loops++ < 1500) {
      ChassisVelocities cmd = controller.update(robot.pose, DT);
      boolean slow = loops * DT < path.totalTimeSeconds();
      robot.step(slow ? new ChassisVelocities(cmd.vx / 3, cmd.vy / 3, cmd.omega / 3) : cmd);
    }
    assertEquals(MotionState.ARRIVED, controller.getState());
    assertEquals(4.0, robot.pose.getX(), 0.05);
    assertEquals(4.0, robot.pose.getY(), 0.05);
  }

  @Test
  void synthesizedSamplesStartAndEndAtRestAndRespectSpeedAndAcceleration() {
    AutoPath path =
        PathImporter.fromWaypoints(
            "loop",
            List.of(
                new Pose2d(2.2, 4.0, new Rotation2d()),
                new Pose2d(3.4, 5.5, new Rotation2d()),
                new Pose2d(6.0, 5.5, new Rotation2d()),
                new Pose2d(6.8, 4.0, Rotation2d.fromDegrees(180))),
            2.5);
    List<TrajectorySample> s = path.samples();
    assertEquals(0.0, speed(s.get(0)), 1e-9);
    assertEquals(0.0, speed(s.get(s.size() - 1)), 1e-9);
    assertEquals(6.8, s.get(s.size() - 1).pose().getX(), 1e-9);
    for (int i = 1; i < s.size(); i++) {
      assertTrue(speed(s.get(i)) <= 2.5 + 1e-9);
      double dt = s.get(i).timestampSeconds() - s.get(i - 1).timestampSeconds();
      assertTrue(dt > 0.0);
    }
  }

  private static double speed(TrajectorySample s) {
    return Math.hypot(s.fieldVelocities().vx, s.fieldVelocities().vy);
  }
}
