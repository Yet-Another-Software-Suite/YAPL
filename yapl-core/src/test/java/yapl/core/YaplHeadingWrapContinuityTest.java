// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.OptionalDouble;
import java.util.stream.Stream;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.MethodSource;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.safety.CbfObstacleFilter;
import yapl.core.trajectory.AutoPath;
import yapl.core.trajectory.TrajectorySample;

/**
 * Heading wrap checks for YAPL's holonomic rotation math: {@link AutoPath} sample interpolation and
 * synthesis, the {@link PolarDriveToPose} and {@link PolylineFollower} heading loops, red alliance
 * flipping, and closed-loop trajectory tracking in {@link MotionController}.
 *
 * <p>Every heading YAPL reports must stay in [-pi, pi], cross the +/-pi seam the short way, treat
 * +pi and -pi as the same heading, and keep commanded angular velocity inside its limits.
 */
class YaplHeadingWrapContinuityTest {
  private static final double EPS = 1e-9;
  private static final double ANGLE_EPS = 1e-6;
  private static final double DT = 0.02;

  /** {@link AutoPath} spreads synthesized heading changes at no more than half a turn per second. */
  private static final double SYNTH_MAX_OMEGA = Math.PI;

  private static final double POLAR_HEADING_KP = 6.0;
  private static final double POLYLINE_HEADING_KP = 5.0;

  /** Angular limits low enough that the clamp and slew limiter actually engage. */
  private static final MotionConstraints ANGULAR_LIMITS =
      new MotionConstraints(3.0, 6.0, 3.0, 10.0, 0.04, Math.toRadians(2.5), 0.5, 5.0);

  private static final AllianceFlipper FLIPPER =
      new AllianceFlipper(16.541, 8.069, AllianceFlipper.FlipMode.ROTATIONAL_180);

  /** Start heading, goal heading, and the signed short-way sweep between them, in degrees. */
  static Stream<Arguments> seamCrossings() {
    return Stream.of(
        Arguments.of(170.0, -170.0, 20.0),
        Arguments.of(-170.0, 170.0, -20.0),
        Arguments.of(179.0, -179.0, 2.0),
        Arguments.of(-179.9, 179.9, -0.2),
        Arguments.of(135.0, -135.0, 90.0),
        Arguments.of(91.0, -91.0, 178.0),
        Arguments.of(10.0, -170.5, 179.5),
        Arguments.of(-10.0, 170.5, -179.5));
  }

  // ---------------------------------------------------------------------------------------------
  // Shortest-path interpolation across the +/-pi seam
  // ---------------------------------------------------------------------------------------------

  @ParameterizedTest(name = "{0} deg -> {1} deg sweeps {2} deg")
  @MethodSource("seamCrossings")
  void sampledHeadingTakesTheShortArcAcrossTheSeam(double fromDeg, double toDeg, double sweepDeg) {
    double from = Math.toRadians(fromDeg);
    double to = Math.toRadians(toDeg);
    double sweep = Math.toRadians(sweepDeg);
    double duration = 1.0;
    AutoPath path = twoSamplePath(from, to, duration);

    int steps = 1000;
    double prev = from;
    for (int i = 0; i <= steps; i++) {
      double t = duration * i / steps;
      double heading = headingAt(path, t, false);
      assertInPrincipalRange(heading, "heading at t=" + t);
      assertEquals(
          sweep * (t / duration),
          shortestDelta(from, heading),
          ANGLE_EPS,
          "heading at t=" + t + " must sit on the short arc from " + fromDeg + " deg");
      double step = shortestDelta(prev, heading);
      assertTrue(
          Math.abs(step) <= Math.abs(sweep) / steps + ANGLE_EPS,
          "heading jumped " + Math.toDegrees(step) + " deg between samples at t=" + t);
      prev = heading;
    }
    assertEquals(0.0, shortestDelta(to, headingAt(path, duration, false)), ANGLE_EPS);
  }

  @ParameterizedTest(name = "{0} deg -> {1} deg sweeps {2} deg")
  @MethodSource("seamCrossings")
  void synthesizedDriveAcrossTheSeamTurnsTheShortWayWithinTheRateLimit(
      double fromDeg, double toDeg, double sweepDeg) {
    AutoPath path =
        new AutoPath(
            "seam-drive",
            List.of(
                new Pose2d(-1.0, 0.0, Rotation2d.fromDegrees(fromDeg)),
                new Pose2d(1.0, 0.0, Rotation2d.fromDegrees(toDeg))),
            List.of(),
            List.of(),
            3.0,
            FLIPPER);

    assertSynthesizedSweep(path.samples(), Math.toRadians(toDeg), Math.toRadians(sweepDeg));
  }

  @ParameterizedTest(name = "{0} deg -> {1} deg sweeps {2} deg")
  @MethodSource("seamCrossings")
  void synthesizedTurnInPlaceAcrossTheSeamTurnsTheShortWayWithinTheRateLimit(
      double fromDeg, double toDeg, double sweepDeg) {
    AutoPath path =
        new AutoPath(
            "seam-spin",
            List.of(
                new Pose2d(0.5, 0.5, Rotation2d.fromDegrees(fromDeg)),
                new Pose2d(0.5, 0.5, Rotation2d.fromDegrees(toDeg))),
            List.of(),
            List.of(),
            3.0,
            FLIPPER);

    assertSynthesizedSweep(path.samples(), Math.toRadians(toDeg), Math.toRadians(sweepDeg));
    assertEquals(
        Math.abs(Math.toRadians(sweepDeg)) / SYNTH_MAX_OMEGA,
        path.totalTimeSeconds(),
        1e-9,
        "a turn in place runs at exactly half a turn per second");
  }

  @Test
  void redFlipMovesAZeroCrossingOntoTheSeamWithoutUnwinding() {
    // Blue sweeps 10 deg -> -10 deg through 0. ROTATIONAL_180 puts Red at -170 deg -> 170 deg,
    // which must sweep clockwise through pi, not counterclockwise through 0.
    double duration = 1.0;
    AutoPath path = twoSamplePath(Math.toRadians(10.0), Math.toRadians(-10.0), duration);
    double redStart = Math.toRadians(-170.0);
    double sweep = Math.toRadians(-20.0);

    for (int i = 0; i <= 100; i++) {
      double t = duration * i / 100.0;
      TrajectorySample red = path.sampleAt(t, true).orElseThrow();
      double heading = red.pose().getRotation().getRadians();
      assertInPrincipalRange(heading, "red heading at t=" + t);
      assertEquals(sweep * (t / duration), shortestDelta(redStart, heading), ANGLE_EPS);
      assertTrue(
          Math.cos(heading) <= Math.cos(Math.toRadians(170.0)) + ANGLE_EPS,
          "red heading " + Math.toDegrees(heading) + " deg left the arc around pi");
      assertTrue(red.fieldVelocities().omega < 0.0, "red omega must turn clockwise");
    }
  }

  // ---------------------------------------------------------------------------------------------
  // 180-degree boundary stability
  // ---------------------------------------------------------------------------------------------

  @Test
  void plusPiAndMinusPiInterpolateAsTheSameHeading() {
    for (double[] ends : new double[][] {{Math.PI, -Math.PI}, {-Math.PI, Math.PI}}) {
      AutoPath path = twoSamplePath(ends[0], ends[1], 1.0);
      for (int i = 0; i <= 100; i++) {
        double heading = headingAt(path, i / 100.0, false);
        assertInPrincipalRange(heading, "heading");
        assertEquals(
            0.0,
            shortestDelta(Math.PI, heading),
            ANGLE_EPS,
            "interpolating " + ends[0] + " -> " + ends[1] + " must not spin");
      }
    }
  }

  @Test
  void plusPiToMinusPiWaypointsSynthesizeNoRotation() {
    Pose2d start = new Pose2d(-1.0, 0.0, new Rotation2d(Math.PI));
    Pose2d end = new Pose2d(1.0, 0.0, new Rotation2d(-Math.PI));
    AutoPath seam =
        new AutoPath("pi-seam", List.of(start, end), List.of(), List.of(), 3.0, FLIPPER);
    AutoPath straight =
        new AutoPath(
            "straight",
            List.of(
                new Pose2d(-1.0, 0.0, new Rotation2d()), new Pose2d(1.0, 0.0, new Rotation2d())),
            List.of(),
            List.of(),
            3.0,
            FLIPPER);

    for (TrajectorySample s : seam.samples()) {
      assertEquals(0.0, shortestDelta(Math.PI, s.pose().getRotation().getRadians()), ANGLE_EPS);
      assertEquals(0.0, s.fieldVelocities().omega, ANGLE_EPS, "no rotation between +pi and -pi");
    }
    assertEquals(
        straight.totalTimeSeconds(),
        seam.totalTimeSeconds(),
        1e-9,
        "a +pi/-pi relabel must not slow the drive down for a phantom turn");

    AutoPath spin =
        new AutoPath(
            "pi-spin",
            List.of(
                new Pose2d(0.0, 0.0, new Rotation2d(Math.PI)),
                new Pose2d(0.0, 0.0, new Rotation2d(-Math.PI))),
            List.of(),
            List.of(),
            3.0,
            FLIPPER);
    assertEquals(0.0, spin.totalTimeSeconds(), 1e-9, "a +pi/-pi relabel in place is not a turn");
  }

  @Test
  void headingLoopsTreatPlusPiAndMinusPiAsZeroError() {
    Pose2d current = new Pose2d(1.0, 1.0, new Rotation2d(-Math.PI));
    Pose2d goal = new Pose2d(1.0, 1.0, new Rotation2d(Math.PI));

    PolarDriveToPose polar = new PolarDriveToPose(3.5, POLAR_HEADING_KP, 0.04);
    for (int i = 0; i < 5; i++) {
      ChassisVelocities out =
          polar.calculate(current, goal, ANGULAR_LIMITS, DT, OptionalDouble::empty);
      assertEquals(0.0, out.omega, EPS, "polar aligner must not rotate between +pi and -pi");
    }
    assertTrue(polar.isArrived(), "+pi and -pi headings are already aligned");

    PolylineFollower polyline = new PolylineFollower(3.0, 2.5, POLYLINE_HEADING_KP, 0.35);
    polyline.setPath(
        List.of(new Translation2d(1.0, 1.0), new Translation2d(4.0, 1.0)),
        goal.getRotation(),
        new ChassisVelocities(0.0, 0.0, 0.0));
    for (int i = 0; i < 5; i++) {
      ChassisVelocities out =
          polyline.calculate(current, ANGULAR_LIMITS, DT, OptionalDouble::empty);
      assertEquals(0.0, out.omega, EPS, "polyline follower must not rotate between +pi and -pi");
    }
  }

  @Test
  void exactHalfTurnDirectionDoesNotDependOnThePiLabel() {
    for (double len : new double[] {2.0, 0.0}) {
      List<TrajectorySample> toPlus = halfTurnSamples(len, new Rotation2d(Math.PI));
      List<TrajectorySample> toMinus = halfTurnSamples(len, new Rotation2d(-Math.PI));
      assertEquals(toPlus.size(), toMinus.size(), "same timing for +pi and -pi goals");
      for (int i = 0; i < toPlus.size(); i++) {
        TrajectorySample a = toPlus.get(i);
        TrajectorySample b = toMinus.get(i);
        assertEquals(a.timestampSeconds(), b.timestampSeconds(), EPS);
        assertEquals(
            0.0,
            shortestDelta(a.pose().getRotation().getRadians(), b.pose().getRotation().getRadians()),
            ANGLE_EPS,
            "sample " + i + " heading differs between +pi and -pi goals");
        assertEquals(a.fieldVelocities().omega, b.fieldVelocities().omega, EPS);
      }
      // Either direction is a valid half turn, but it must be exactly half a turn, in one
      // direction, with no reversal.
      double sweep = unwrappedSweep(toPlus);
      assertEquals(Math.PI, Math.abs(sweep), ANGLE_EPS, "a 180 deg turn sweeps exactly pi");
      assertSynthesizedSweep(toPlus, Math.PI, sweep);
    }
  }

  @ParameterizedTest(name = "goal heading {0} rad")
  @ValueSource(doubles = {0.0, 1.0, Math.PI / 2.0, -Math.PI / 2.0, 3.0, Math.PI, -Math.PI})
  void polarAlignerCommitsToOneDirectionFromAnExactHalfTurn(double goalRad) {
    Rotation2d goalHeading = new Rotation2d(goalRad);
    Pose2d goal = new Pose2d(0.0, 0.0, goalHeading);
    Rotation2d heading = goalHeading.plus(new Rotation2d(Math.PI));
    PolarDriveToPose polar = new PolarDriveToPose(3.5, POLAR_HEADING_KP, 0.1);

    double committedSign = 0.0;
    boolean converging = true;
    double prevOmega = 0.0;
    double unwrapped = 0.0;
    int loops = 0;
    while (!polar.isArrived()) {
      assertTrue(++loops <= 250, "aligner did not settle a half turn within 5 s");
      ChassisVelocities out =
          polar.calculate(
              new Pose2d(0.0, 0.0, heading), goal, ANGULAR_LIMITS, DT, OptionalDouble::empty);
      assertAngularBounds(out.omega, prevOmega, "polar half turn loop " + loops);
      double err = Math.abs(goalHeading.minus(heading).getRadians());
      if (converging && err < Math.toRadians(20.0)) {
        converging = false; // Past this point a small overshoot and correction is allowed.
      }
      if (converging && Math.abs(out.omega) > EPS) {
        if (committedSign == 0.0) {
          committedSign = Math.signum(out.omega);
        }
        assertEquals(
            committedSign,
            Math.signum(out.omega),
            "omega reversed mid-turn at loop " + loops + " (error " + Math.toDegrees(err) + ")");
      }
      Rotation2d next = heading.plus(new Rotation2d(out.omega * DT));
      unwrapped += shortestDelta(heading.getRadians(), next.getRadians());
      heading = next;
      prevOmega = out.omega;
    }
    assertEquals(Math.PI, Math.abs(unwrapped), Math.toRadians(2.5), "turned once, half a turn");
  }

  @Test
  void headingNoiseStraddlingTheHalfTurnKeepsAngularCommandsBounded() {
    // A pose estimate jittering around an exact 180 deg error flips the wrapped error between
    // +pi and -pi every loop. The commands may chatter but must never leave their limits.
    Rotation2d goalHeading = Rotation2d.fromDegrees(37.0);
    Pose2d goal = new Pose2d(2.0, 1.0, goalHeading);
    PolarDriveToPose polar = new PolarDriveToPose(3.5, POLAR_HEADING_KP, 0.1);
    PolylineFollower polyline = new PolylineFollower(3.0, 2.5, POLYLINE_HEADING_KP, 0.35);
    polyline.setPath(
        List.of(new Translation2d(0.0, 0.0), new Translation2d(8.0, 0.0)),
        goalHeading,
        new ChassisVelocities(0.0, 0.0, 0.0));

    double prevPolar = 0.0;
    double prevPolyline = 0.0;
    for (int i = 0; i < 200; i++) {
      double jitter = (i % 2 == 0 ? 1.0 : -1.0) * 1e-4;
      Rotation2d heading = goalHeading.plus(new Rotation2d(Math.PI + jitter));
      ChassisVelocities p =
          polar.calculate(
              new Pose2d(2.0, 1.0, heading), goal, ANGULAR_LIMITS, DT, OptionalDouble::empty);
      assertAngularBounds(p.omega, prevPolar, "polar jitter loop " + i);
      prevPolar = p.omega;

      ChassisVelocities f =
          polyline.calculate(
              new Pose2d(0.0, 0.0, heading), ANGULAR_LIMITS, DT, OptionalDouble::empty);
      assertAngularBounds(f.omega, prevPolyline, "polyline jitter loop " + i);
      prevPolyline = f.omega;
    }
  }

  // ---------------------------------------------------------------------------------------------
  // Angular velocity bounds
  // ---------------------------------------------------------------------------------------------

  @ParameterizedTest(name = "{0} deg -> {1} deg sweeps {2} deg")
  @MethodSource("seamCrossings")
  void headingLoopsDriveTheShortWayAcrossTheSeamWithinLimits(
      double fromDeg, double toDeg, double sweepDeg) {
    double sweep = Math.toRadians(sweepDeg);
    double max = ANGULAR_LIMITS.maxAngularRadPerSec();
    Pose2d current = new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(fromDeg));
    Pose2d goal = new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(toDeg));

    PolarDriveToPose polar = new PolarDriveToPose(3.5, POLAR_HEADING_KP, 0.1);
    PolylineFollower polyline = new PolylineFollower(3.0, 2.5, POLYLINE_HEADING_KP, 0.35);
    polyline.setPath(
        List.of(new Translation2d(0.0, 0.0), new Translation2d(8.0, 0.0)),
        goal.getRotation(),
        new ChassisVelocities(0.0, 0.0, 0.0));

    // Hold the robot still so each loop settles on its steady-state heading command.
    double prevPolar = 0.0;
    double prevPolyline = 0.0;
    ChassisVelocities p = null;
    ChassisVelocities f = null;
    for (int i = 0; i < 100; i++) {
      p = polar.calculate(current, goal, ANGULAR_LIMITS, DT, OptionalDouble::empty);
      f = polyline.calculate(current, ANGULAR_LIMITS, DT, OptionalDouble::empty);
      assertAngularBounds(p.omega, prevPolar, "polar seam loop " + i);
      assertAngularBounds(f.omega, prevPolyline, "polyline seam loop " + i);
      assertTrue(p.omega * sweep >= 0.0, "polar omega turned the long way at loop " + i);
      assertTrue(f.omega * sweep >= 0.0, "polyline omega turned the long way at loop " + i);
      prevPolar = p.omega;
      prevPolyline = f.omega;
    }
    assertEquals(Math.clamp(POLAR_HEADING_KP * sweep, -max, max), p.omega, ANGLE_EPS);
    assertEquals(Math.clamp(POLYLINE_HEADING_KP * sweep, -max, max), f.omega, ANGLE_EPS);
  }

  @ParameterizedTest(name = "{0} deg -> {1} deg sweeps {2} deg")
  @MethodSource("trackedSeamSweeps")
  void motionControllerTracksASeamCrossingTrajectoryWithinAngularLimits(
      double fromDeg, double toDeg, double sweepDeg) {
    MotionConstraints limits =
        new MotionConstraints(3.0, 6.0, 2.0, 8.0, 0.04, Math.toRadians(2.5), 0.5, 5.0);
    Pose2d start = new Pose2d(-1.0, 0.0, Rotation2d.fromDegrees(fromDeg));
    Pose2d end = new Pose2d(1.0, 0.0, Rotation2d.fromDegrees(toDeg));
    AutoPath path =
        new AutoPath("seam-track", List.of(start, end), List.of(), List.of(), 2.0, FLIPPER);
    MotionController controller =
        new MotionController(
            new BitSetThetaStarPathfinder(new NavGrid(16.541, 8.069, 0.2)),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            FLIPPER,
            () -> false);

    controller.startFollowTrajectory(start, path, limits);
    Pose2d pose = start;
    double unwrapped = 0.0;
    double arcEdgeCos = Math.cos(Math.toRadians(180.0 - Math.abs(sweepDeg) / 2.0 - 10.0));
    int loops = 0;
    while (!controller.isFinished()) {
      assertTrue(++loops <= 500, "trajectory did not finish within 10 s");
      ChassisVelocities cmd = controller.update(pose, DT);
      assertTrue(
          Math.abs(cmd.omega) <= limits.maxAngularRadPerSec() + EPS,
          "omega " + cmd.omega + " exceeds the limit at loop " + loops);
      Rotation2d next = pose.getRotation().plus(new Rotation2d(cmd.omega * DT));
      unwrapped += shortestDelta(pose.getRotation().getRadians(), next.getRadians());
      pose = new Pose2d(pose.getX() + cmd.vx * DT, pose.getY() + cmd.vy * DT, next);
      assertTrue(
          Math.cos(next.getRadians()) <= arcEdgeCos,
          "robot heading " + next.getDegrees() + " deg swung toward 0 instead of through pi");
    }

    assertEquals(MotionController.MotionState.ARRIVED, controller.getState());
    assertEquals(
        Math.toRadians(sweepDeg),
        unwrapped,
        Math.toRadians(5.0),
        "robot must turn the short way across the seam, once");
    assertEquals(
        0.0,
        shortestDelta(end.getRotation().getRadians(), pose.getRotation().getRadians()),
        limits.headingToleranceRad() + EPS);
  }

  static Stream<Arguments> trackedSeamSweeps() {
    return Stream.of(
        Arguments.of(150.0, -150.0, 60.0),
        Arguments.of(-150.0, 150.0, -60.0),
        Arguments.of(175.0, -175.0, 10.0));
  }

  // ---------------------------------------------------------------------------------------------
  // Helpers (independent of the production wrap code)
  // ---------------------------------------------------------------------------------------------

  /** Signed shortest rotation from {@code fromRad} to {@code toRad}, in (-pi, pi]. */
  private static double shortestDelta(double fromRad, double toRad) {
    double d = toRad - fromRad;
    return Math.atan2(Math.sin(d), Math.cos(d));
  }

  private static void assertInPrincipalRange(double rad, String what) {
    assertTrue(
        rad >= -Math.PI - EPS && rad <= Math.PI + EPS, what + " is outside [-pi, pi]: " + rad);
  }

  private static void assertAngularBounds(double omega, double prevOmega, String where) {
    assertTrue(Double.isFinite(omega), where + ": omega is not finite");
    assertTrue(
        Math.abs(omega) <= ANGULAR_LIMITS.maxAngularRadPerSec() + EPS,
        where + ": |omega| " + omega + " exceeds maxAngularRadPerSec");
    assertTrue(
        Math.abs(omega - prevOmega) <= ANGULAR_LIMITS.maxAngularAccelRadPerSec2() * DT + EPS,
        where + ": omega step " + (omega - prevOmega) + " exceeds maxAngularAccel * dt");
  }

  private static double headingAt(AutoPath path, double t, boolean flipForRed) {
    return path.sampleAt(t, flipForRed).orElseThrow().pose().getRotation().getRadians();
  }

  /** Two explicit samples, 1 m apart, whose headings are {@code fromRad} and {@code toRad}. */
  private static AutoPath twoSamplePath(double fromRad, double toRad, double durationSeconds) {
    double omega = shortestDelta(fromRad, toRad) / durationSeconds;
    ChassisVelocities v = new ChassisVelocities(1.0 / durationSeconds, 0.0, omega);
    return new AutoPath(
        "two-sample",
        List.of(),
        List.of(
            new TrajectorySample(0.0, new Pose2d(0.0, 0.0, new Rotation2d(fromRad)), v),
            new TrajectorySample(durationSeconds, new Pose2d(1.0, 0.0, new Rotation2d(toRad)), v)),
        List.of(),
        3.0,
        FLIPPER);
  }

  private static List<TrajectorySample> halfTurnSamples(double lengthMeters, Rotation2d goal) {
    return new AutoPath(
            "half-turn",
            List.of(new Pose2d(0.0, 0.0, new Rotation2d()), new Pose2d(lengthMeters, 0.0, goal)),
            List.of(),
            List.of(),
            3.0,
            FLIPPER)
        .samples();
  }

  private static double unwrappedSweep(List<TrajectorySample> samples) {
    double total = 0.0;
    for (int i = 1; i < samples.size(); i++) {
      total +=
          shortestDelta(
              samples.get(i - 1).pose().getRotation().getRadians(),
              samples.get(i).pose().getRotation().getRadians());
    }
    return total;
  }

  /**
   * Checks synthesized samples: headings stay in [-pi, pi], move monotonically in the direction of
   * {@code sweep}, add up to exactly {@code sweep}, never turn faster than half a turn per second
   * (by finite difference or by the sampled omega), and end on {@code goalRad}.
   */
  private static void assertSynthesizedSweep(
      List<TrajectorySample> samples, double goalRad, double sweep) {
    assertTrue(samples.size() >= 2, "expected synthesized samples");
    double total = 0.0;
    for (int i = 1; i < samples.size(); i++) {
      TrajectorySample prev = samples.get(i - 1);
      TrajectorySample cur = samples.get(i);
      double heading = cur.pose().getRotation().getRadians();
      assertInPrincipalRange(heading, "sample " + i + " heading");
      double dt = cur.timestampSeconds() - prev.timestampSeconds();
      assertTrue(dt > 0.0, "sample timestamps must increase at " + i);
      double step = shortestDelta(prev.pose().getRotation().getRadians(), heading);
      assertTrue(step * sweep >= -ANGLE_EPS, "heading reversed at sample " + i);
      assertTrue(
          Math.abs(step) <= SYNTH_MAX_OMEGA * dt + ANGLE_EPS,
          "heading rate " + step / dt + " rad/s exceeds half a turn per second at sample " + i);
      double omega = cur.fieldVelocities().omega;
      assertTrue(Math.abs(omega) <= SYNTH_MAX_OMEGA + EPS, "sample omega " + omega + " too fast");
      assertTrue(omega * sweep >= -EPS, "sample omega opposes the sweep at sample " + i);
      total += step;
    }
    assertEquals(sweep, total, ANGLE_EPS, "total heading sweep");
    double last = samples.get(samples.size() - 1).pose().getRotation().getRadians();
    assertEquals(0.0, shortestDelta(goalRad, last), ANGLE_EPS, "final heading");
  }
}
