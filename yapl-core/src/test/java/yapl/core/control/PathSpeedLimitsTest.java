// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.control;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.MotionConstraints;
import yapl.core.trajectory.AutoPath;
import yapl.core.trajectory.PathImporter;
import yapl.core.trajectory.TrajectorySample;

/** Corners with repeated points, and curves drawn as many small bends, must slow the robot down. */
class PathSpeedLimitsTest {
  private static final double MAX_SPEED = 3.0;
  private static final double ACCEL = 3.0;
  private static final double SQUARE_CORNER_SPEED = Math.sqrt(0.9) / Math.sqrt(2.0);

  private static final MotionConstraints CONSTRAINTS =
      new MotionConstraints(
          MAX_SPEED,
          ACCEL,
          Math.toRadians(360),
          Math.toRadians(720),
          0.04,
          Math.toRadians(2.5),
          1.0,
          5.0);

  private static Translation2d p(double x, double y) {
    return new Translation2d(x, y);
  }

  /** Out along y = 1, a half circle, and back along y = 1 + 2 * radius. */
  private static List<Translation2d> uTurn(double radius, double stepDegrees) {
    List<Translation2d> points = new ArrayList<>();
    points.add(p(1, 1));
    for (double deg = 0; deg <= 180 + 1e-9; deg += stepDegrees) {
      double rad = Math.toRadians(deg);
      points.add(p(4.5 + radius * Math.sin(rad), 1 + radius - radius * Math.cos(rad)));
    }
    points.add(p(1, 1 + 2 * radius));
    return points;
  }

  /** How far past {@code xLimit} a robot that lags its commands by 0.15 s swings. */
  private static double overshoot(List<Translation2d> route, double xLimit) {
    PolylineFollower follower = PolylineFollower.defaultSwerve();
    follower.setPath(route, new Rotation2d(), new ChassisVelocities(0, 0, 0));
    double dt = 0.02;
    double k = dt / (0.15 + dt);
    double x = route.get(0).getX();
    double y = route.get(0).getY();
    double vx = 0;
    double vy = 0;
    double worst = 0;
    int loops = 0;
    while (follower.getRemainingDistanceMeters(p(x, y)) > 0.3) {
      assertTrue(loops++ < 2000, "never reached the end");
      ChassisVelocities cmd =
          follower.calculate(new Pose2d(x, y, new Rotation2d()), CONSTRAINTS, dt, null);
      vx += (cmd.vx - vx) * k;
      vy += (cmd.vy - vy) * k;
      x += vx * dt;
      y += vy * dt;
      worst = Math.max(worst, x - xLimit);
    }
    return worst;
  }

  private static double speed(TrajectorySample s) {
    return Math.hypot(s.fieldVelocities().vx, s.fieldVelocities().vy);
  }

  private static AutoPath autoPath(List<Translation2d> route) {
    List<Pose2d> poses = route.stream().map(t -> new Pose2d(t, new Rotation2d())).toList();
    return PathImporter.fromWaypoints("route", poses, MAX_SPEED);
  }

  @ParameterizedTest
  @ValueSource(doubles = {0.0, 1e-4, 0.005})
  void repeatedCornerPointKeepsTheCornerSpeed(double gap) {
    List<Translation2d> route = List.of(p(1, 1), p(5, 1), p(5, 1 + gap), p(5, 5));
    assertEquals(
        SQUARE_CORNER_SPEED, PathSpeedLimits.cornerSpeedAt(route, 1, MAX_SPEED, ACCEL), 0.01);
    assertEquals(
        SQUARE_CORNER_SPEED, PathSpeedLimits.cornerSpeedAt(route, 2, MAX_SPEED, ACCEL), 0.01);
    assertTrue(overshoot(route, 5.0) < 0.3);
    for (TrajectorySample s : autoPath(route).samples()) {
      if (s.pose().getTranslation().getDistance(p(5, 1)) < 1e-9) {
        assertTrue(speed(s) <= SQUARE_CORNER_SPEED + 0.01, "took the corner at " + speed(s));
      }
    }
  }

  @ParameterizedTest
  @ValueSource(doubles = {45, 15, 5, 1})
  void curveDrawnAsSmallBendsStaysNearTheRoute(double stepDegrees) {
    double worst = overshoot(uTurn(0.5, stepDegrees), 5.0);
    assertTrue(worst < 0.3, "swung " + worst + "m wide");
  }

  @ParameterizedTest
  @ValueSource(doubles = {15, 5, 1})
  void autoPathKeepsSidewaysAccelerationWithinTheLimit(double stepDegrees) {
    List<Translation2d> route = uTurn(0.5, stepDegrees);
    double fastestAtBend = 0.0;
    double fastest = 0.0;
    for (TrajectorySample s : autoPath(route).samples()) {
      // The middle of the half circle, away from the straights.
      if (s.pose().getX() < 4.75) {
        continue;
      }
      fastest = Math.max(fastest, speed(s));
      if (route.stream().anyMatch(t -> t.getDistance(s.pose().getTranslation()) < 1e-6)) {
        fastestAtBend = Math.max(fastestAtBend, speed(s));
      }
    }
    // v^2 / R = ACCEL at each bend. The robot may speed up a little on the straight in between.
    assertEquals(Math.sqrt(ACCEL * 0.5), fastestAtBend, 1e-6);
    assertTrue(fastest < 1.15 * fastestAtBend, "reached " + fastest + " between bends");
  }

  @Test
  void tightFilletIsAsSlowAsTheCornerItRounds() {
    List<Translation2d> route = new ArrayList<>();
    route.add(p(1, 1));
    for (double deg = 0; deg <= 90 + 1e-9; deg += 15) {
      double rad = Math.toRadians(deg);
      route.add(p(4.95 + 0.05 * Math.sin(rad), 1.05 - 0.05 * Math.cos(rad)));
    }
    route.add(p(5, 5));
    assertTrue(overshoot(route, 5.0) < 0.3);
  }

  @Test
  void roundedCoordinatesDoNotSlowAStraightLine() {
    List<Translation2d> route = new ArrayList<>();
    for (int i = 0; i <= 200; i++) {
      double x = 1 + i * 0.02;
      route.add(p(Math.round(x * 1000) / 1000.0, Math.round((1 + 0.37 * x) * 1000) / 1000.0));
    }
    for (int i = 20; i < 180; i++) {
      double limit = PathSpeedLimits.cornerSpeedAt(route, i, MAX_SPEED, ACCEL);
      assertTrue(limit > 0.8 * MAX_SPEED, "point " + i + " limited to " + limit);
    }
  }

  @Test
  void curveLimitNeverGoesBelowTheTurnBackSpeed() {
    double turnBack = PathSpeedLimits.cornerSpeed(p(0, 0), p(1, 0), p(0, 0), MAX_SPEED, ACCEL);
    List<Translation2d> route = List.of(p(0, 0), p(1, 0), p(0, 0.001));
    assertEquals(turnBack, PathSpeedLimits.cornerSpeedAt(route, 1, MAX_SPEED, ACCEL), 1e-3);
  }
}
