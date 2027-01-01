// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import yapl.core.control.PathSpeedLimits;

/**
 * Curvature speed caps of synthesized {@link AutoPath} trajectories. The acceleration given to the
 * path is also its lateral limit, so a bend of curvature {@code kappa} is capped at {@code
 * sqrt(accel / |kappa|)}. Isolated sharp corners are capped by the corner tolerance instead.
 */
class YaplCurvatureVelocityLimitTest {
  private static final double MAX_SPEED = 5.0;
  private static final double ACCEL = 3.0;
  private static final double EPSILON = 1e-6;

  private static Translation2d p(double x, double y) {
    return new Translation2d(x, y);
  }

  private static AutoPath path(List<Translation2d> points, double maxSpeed, double accel) {
    List<Pose2d> poses = points.stream().map(t -> new Pose2d(t, new Rotation2d())).toList();
    return new AutoPath("curvature", poses, List.of(), List.of(), maxSpeed, accel, null);
  }

  /** A half circle from the origin. A positive {@code side} turns left, a negative one right. */
  private static List<Translation2d> halfCircle(double radius, int stepDegrees, int side) {
    List<Translation2d> points = new ArrayList<>();
    for (int degrees = 0; degrees <= 180; degrees += stepDegrees) {
      double angle = Math.toRadians(degrees);
      points.add(p(radius * Math.sin(angle), side * radius * (1.0 - Math.cos(angle))));
    }
    return points;
  }

  private static double speed(TrajectorySample sample) {
    return Math.hypot(sample.fieldVelocities().vx, sample.fieldVelocities().vy);
  }

  private static double speedAt(AutoPath path, Translation2d point) {
    return speed(
        path.samples().stream()
            .filter(s -> s.pose().getTranslation().getDistance(point) < EPSILON)
            .findFirst()
            .orElseThrow(() -> new AssertionError("no sample at " + point)));
  }

  @ParameterizedTest
  @CsvSource({
    "0.5, 15, 3.0, 1",
    "1.0, 10, 3.0, 1",
    "1.0, 10, 3.0, -1",
    "1.0, 10, 6.0, 1",
    "2.0, 5, 3.0, -1"
  })
  void arcSpeedIsCappedByLateralAcceleration(
      double radius, int stepDegrees, double accel, int side) {
    List<Translation2d> points = halfCircle(radius, stepDegrees, side);
    AutoPath path = path(points, MAX_SPEED, accel);
    double curvature = 1.0 / radius;
    double cap = Math.sqrt(accel / curvature);
    double chord = points.get(0).getDistance(points.get(1));

    for (int i = 1; i < points.size() - 1; i++) {
      assertEquals(
          cap, PathSpeedLimits.cornerSpeedAt(points, i, MAX_SPEED, accel), EPSILON, "point " + i);
    }
    // At each waypoint: the curvature cap, unless still speeding up from or braking to rest.
    for (int i = 0; i < points.size(); i++) {
      double fromEnd = Math.min(i, points.size() - 1 - i) * chord;
      double expected = Math.min(cap, Math.sqrt(2.0 * accel * fromEnd));
      assertEquals(expected, speedAt(path, points.get(i)), EPSILON, "point " + i);
    }
    // Between waypoints the profile may speed up along a chord, by at most v^2 += accel * chord.
    double betweenBound = Math.sqrt(cap * cap + accel * chord);
    for (TrajectorySample sample : path.samples()) {
      assertTrue(speed(sample) <= betweenBound + EPSILON, "reached " + speed(sample));
    }
  }

  @Test
  void cruiseSpeedStillAppliesWhenItIsBelowTheCurvatureCap() {
    // sqrt(3 * 2) is about 2.45 m/s, above the 1.5 m/s cruise speed.
    for (TrajectorySample sample : path(halfCircle(2.0, 5, 1), 1.5, ACCEL).samples()) {
      assertTrue(speed(sample) <= 1.5 + EPSILON, "reached " + speed(sample));
    }
  }

  @Test
  void zeroCurvatureStraightLineCruisesAtMaxSpeed() {
    double maxSpeed = 3.0;
    List<Translation2d> points = new ArrayList<>();
    for (int i = 0; i <= 20; i++) {
      points.add(p(0.4 * i, 0.3 * i)); // 0.5 m apart, 10 m in total
    }
    for (int i = 1; i < points.size() - 1; i++) {
      assertEquals(maxSpeed, PathSpeedLimits.cornerSpeedAt(points, i, maxSpeed, ACCEL), EPSILON);
    }

    // Reaching or leaving 3 m/s at 3 m/s^2 takes 1.5 m.
    int cruising = 0;
    for (TrajectorySample sample : path(points, maxSpeed, ACCEL).samples()) {
      double travelled = sample.pose().getTranslation().getDistance(points.get(0));
      assertTrue(speed(sample) <= maxSpeed + EPSILON);
      if (travelled > 1.6 && travelled < 8.4) {
        assertEquals(maxSpeed, speed(sample), EPSILON, "slowed at " + travelled + " m");
        cruising++;
      }
    }
    assertTrue(cruising > 0, "no samples in the cruise section");
  }

  @ParameterizedTest
  @ValueSource(doubles = {45.0, 90.0, 135.0, 180.0})
  void sharpTurnIsClampedToTheCornerToleranceSpeed(double turnDegrees) {
    double turn = Math.toRadians(turnDegrees);
    Translation2d corner = p(4.0, 0.0);
    List<Translation2d> points =
        List.of(p(0.0, 0.0), corner, p(4.0 + 4.0 * Math.cos(turn), 4.0 * Math.sin(turn)));
    double expected =
        Math.sqrt(2.0 * ACCEL * PathSpeedLimits.CORNER_TOLERANCE_METERS)
            / (2.0 * Math.sin(turn / 2.0));

    AutoPath path = path(points, MAX_SPEED, ACCEL);

    assertEquals(expected, speedAt(path, corner), EPSILON);
    assertTrue(expected < MAX_SPEED);
  }
}
