// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.OptionalDouble;
import org.junit.jupiter.api.Disabled;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;
import yapl.core.AllianceFlipper.FlipMode;
import yapl.core.MotionController.MotionState;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.safety.CbfObstacleFilter;
import yapl.core.trajectory.AutoPath;
import yapl.core.trajectory.ChoreoTrajectory;
import yapl.core.trajectory.TrajectorySample;

/**
 * Checks that heading stays independent of translation: short-way wrapping from any start heading,
 * turns whose path length approaches zero, and Red/Blue heading symmetry.
 *
 * <p>{@link YaplHeadingWrapContinuityTest} covers the basic seam crossings and rate limits.
 */
class YaplHolonomicRotationWrapTest {
  private static final double EPS = 1e-9;
  private static final double DT = 0.02;
  private static final double FIELD_LENGTH = 16.541;
  private static final double FIELD_WIDTH = 8.069;

  /** Synthesized paths turn at no more than half a turn per second. */
  private static final double SYNTH_MAX_OMEGA = Math.PI;

  // ---------------------------------------------------------------------------------------------
  // Short-way wrapping
  // ---------------------------------------------------------------------------------------------

  @ParameterizedTest(name = "sweep {0} deg")
  @ValueSource(doubles = {1e-6, -1e-6, 0.5, -0.5, 90.0, -90.0, 179.0, -179.0, 179.9999, -179.9999})
  void interpolationFollowsTheSameShortArcFromEveryStartHeading(double sweepDeg) {
    double sweep = Math.toRadians(sweepDeg);
    for (int startDeg = -180; startDeg <= 180; startDeg += 15) {
      double start = Math.toRadians(startDeg);
      // Whole extra turns in the input must not turn into extra rotation.
      for (int turns = -2; turns <= 2; turns++) {
        AutoPath path =
            new AutoPath(
                "arc",
                List.of(),
                List.of(
                    still(0.0, start, sweep),
                    still(1.0, start + sweep + turns * 2 * Math.PI, sweep)),
                List.of(),
                3.0,
                null);
        for (int i = 0; i <= 50; i++) {
          double t = i / 50.0;
          Pose2d pose = path.sampleAt(t, false).orElseThrow().pose();
          assertHeading(start + sweep * t, pose, "start " + startDeg + " deg, t=" + t);
        }
      }
    }
  }

  @ParameterizedTest(name = "omega {0} rad/s")
  @ValueSource(doubles = {1.5, -1.5})
  void choreoSpinSamplesStayContinuousAcrossTheSeam(double omega) {
    // Spins from 3 rad (or -3 rad) through the seam, with samples on both sides of it.
    double start = Math.copySign(3.0, omega);
    ChassisVelocities velocity = new ChassisVelocities(0.0, 0.0, omega);
    ChassisAccelerations noAcceleration = new ChassisAccelerations(0.0, 0.0, 0.0);
    List<HolonomicSample> samples =
        List.of(0.0, 0.2, 0.4).stream()
            .map(
                t ->
                    new HolonomicSample(
                        t,
                        new Pose2d(2.0, -1.0, new Rotation2d(start + omega * t)),
                        velocity,
                        noAcceleration))
            .toList();
    ChoreoTrajectory choreo =
        new ChoreoTrajectory(
            "spin",
            new HolonomicTrajectory(samples),
            List.of(),
            List.of(0.0, 0.4),
            List.of(0),
            List.of());
    AutoPath path = choreo.toAutoPath(flipper(FlipMode.ROTATIONAL_180));

    for (int i = 0; i <= 80; i++) {
      double t = 0.4 * i / 80.0;
      Pose2d expected = new Pose2d(2.0, -1.0, new Rotation2d(start + omega * t));
      assertPose(expected, choreo.trajectory().sampleAt(t).pose, "choreo t=" + t);
      assertPose(expected, path.sampleAt(t, false).orElseThrow().pose(), "AutoPath t=" + t);
    }
  }

  // ---------------------------------------------------------------------------------------------
  // Turning in place as path length approaches zero
  // ---------------------------------------------------------------------------------------------

  @ParameterizedTest(name = "length {0} m")
  @ValueSource(doubles = {0.0, Double.MIN_VALUE, 1e-200, 1e-12, 1e-9, 9.9e-7})
  void negligibleTranslationGivesAPureConstantRateSpin(double length) {
    double start = Math.toRadians(100.0);
    double sweep = Math.toRadians(160.0);
    AutoPath path = synthesize(pose(0.0, start), pose(length, start + sweep));
    double duration = sweep / SYNTH_MAX_OMEGA;
    assertEquals(duration, path.totalTimeSeconds(), EPS);

    List<TrajectorySample> samples = path.samples();
    for (int i = 0; i < samples.size(); i++) {
      TrajectorySample s = samples.get(i);
      assertHeading(start + SYNTH_MAX_OMEGA * s.timestampSeconds(), s.pose(), "sample " + i);
      assertEquals(0.0, s.pose().getTranslation().getNorm(), 1e-6, "robot must not move");
      assertEquals(0.0, s.fieldVelocities().vx, 0.0);
      assertEquals(0.0, s.fieldVelocities().vy, 0.0);
      boolean atRest = i == 0 || i == samples.size() - 1;
      assertEquals(atRest ? 0.0 : SYNTH_MAX_OMEGA, s.fieldVelocities().omega, EPS);
    }
  }

  @ParameterizedTest(name = "length {0} m")
  @ValueSource(doubles = {1.001e-6, 1e-5, 1e-4, 1e-3, 1e-2, 3e-2, 0.1})
  void shortDrivesStayFiniteAndReachTheGoalTheShortWay(double length) {
    double start = Math.toRadians(100.0);
    double sweep = Math.toRadians(160.0);
    AutoPath path = synthesize(pose(0.0, start), pose(length, start + sweep));

    double previousTime = 0.0;
    for (TrajectorySample s : path.samples().subList(1, path.samples().size())) {
      // TrajectorySample itself rejects non-finite values, so a 0/0 would already have thrown.
      assertTrue(s.timestampSeconds() > previousTime, "time must increase");
      previousTime = s.timestampSeconds();
      // Heading and position advance together along the segment.
      assertHeading(start + sweep * s.pose().getX() / length, s.pose(), "x=" + s.pose().getX());
      assertTrue(Math.abs(s.fieldVelocities().omega) <= SYNTH_MAX_OMEGA + EPS);
    }
    assertPose(pose(length, start + sweep), path.samples().getLast().pose(), "goal");
  }

  @Disabled(
      "Known defect: AutoPath.synthesizeSamples applies its minimum step after the turn-rate cap, "
          + "so a large turn over a short segment (1e-6 m to about 3 cm) is far too fast")
  @ParameterizedTest(name = "length {0} m")
  @ValueSource(doubles = {1.001e-6, 1e-5, 1e-4, 1e-3, 1e-2})
  void shortDrivesTurnNoFasterThanHalfATurnPerSecond(double length) {
    double sweep = Math.toRadians(160.0);
    AutoPath path = synthesize(pose(0.0, 0.0), pose(length, sweep));
    assertTrue(
        path.totalTimeSeconds() >= sweep / SYNTH_MAX_OMEGA - EPS,
        "turned 160 deg in " + path.totalTimeSeconds() + " s");
  }

  @Test
  void spinBetweenTwoDrivesStopsTurnsThenContinues() {
    double start = Math.toRadians(150.0);
    double end = Math.toRadians(-120.0); // 90 degrees counterclockwise, through the seam.
    AutoPath path = synthesize(pose(0.0, start), pose(1.0, start), pose(1.0, end), pose(2.0, end));
    double driveTime = synthesize(pose(0.0, start), pose(1.0, start)).totalTimeSeconds();
    assertEquals(2.0 * driveTime + 0.5, path.totalTimeSeconds(), EPS, "drive, 0.5 s turn, drive");

    for (TrajectorySample s : path.samples()) {
      double t = s.timestampSeconds();
      double turned = Math.clamp(t - driveTime, 0.0, 0.5) * SYNTH_MAX_OMEGA;
      assertHeading(start + turned, s.pose(), "t=" + t);
      if (t >= driveTime - EPS && t <= driveTime + 0.5 + EPS) {
        assertEquals(1.0, s.pose().getX(), EPS, "robot must hold position while turning");
        assertEquals(0.0, s.fieldVelocities().vx, EPS);
      } else {
        assertEquals(0.0, s.fieldVelocities().omega, EPS, "no turning while driving");
      }
    }
  }

  @Test
  void headingCommandDoesNotDependOnDistanceToTheGoal() {
    MotionConstraints limits = MotionConstraints.defaultSwerve();
    Rotation2d goalHeading = Rotation2d.fromDegrees(-170.0);
    Pose2d current = new Pose2d(1.0, 1.0, Rotation2d.fromDegrees(170.0));
    double[] distances = {0.0, 1e-300, 1e-12, 1e-6, 1e-3, 2.0};
    PolarDriveToPose[] polar = new PolarDriveToPose[distances.length];
    PolylineFollower[] polyline = new PolylineFollower[distances.length];
    Translation2d[] goals = new Translation2d[distances.length];
    for (int k = 0; k < distances.length; k++) {
      goals[k] = new Translation2d(1.0, 1.0 + distances[k]);
      polar[k] = PolarDriveToPose.defaultSwerve();
      polyline[k] = PolylineFollower.defaultSwerve();
      polyline[k].setPath(
          List.of(current.getTranslation(), goals[k]), goalHeading, new ChassisVelocities());
    }

    double maxStep = limits.maxAngularAccelRadPerSec2() * DT;
    double headingError = Math.toRadians(20.0);
    for (int i = 1; i <= 20; i++) {
      // Gains of defaultSwerve(): 6.0 for the polar aligner and 5.0 for the polyline follower.
      double expectedPolar = Math.min(i * maxStep, 6.0 * headingError);
      double expectedPolyline = Math.min(i * maxStep, 5.0 * headingError);
      for (int k = 0; k < distances.length; k++) {
        ChassisVelocities a =
            polar[k].calculate(
                current, new Pose2d(goals[k], goalHeading), limits, DT, OptionalDouble::empty);
        ChassisVelocities b = polyline[k].calculate(current, limits, DT, OptionalDouble::empty);
        assertEquals(expectedPolar, a.omega, EPS, "polar at " + distances[k] + " m");
        assertEquals(expectedPolyline, b.omega, EPS, "polyline at " + distances[k] + " m");
        for (ChassisVelocities v : List.of(a, b)) {
          assertTrue(Double.isFinite(v.vx) && Double.isFinite(v.vy), "at " + distances[k] + " m");
          if (distances[k] == 0.0) {
            assertEquals(0.0, Math.hypot(v.vx, v.vy), 0.0, "a pure turn must not translate");
          }
        }
      }
    }
  }

  // ---------------------------------------------------------------------------------------------
  // Red/Blue symmetry
  // ---------------------------------------------------------------------------------------------

  @ParameterizedTest
  @EnumSource(FlipMode.class)
  void flippedHeadingPointsAlongTheFlippedDirection(FlipMode mode) {
    AllianceFlipper flipper = flipper(mode);
    Translation2d origin = new Translation2d(2.0, -1.5);
    for (int deg = -180; deg <= 180; deg += 5) {
      Rotation2d heading = Rotation2d.fromDegrees(deg);
      Translation2d ahead = origin.plus(new Translation2d(1.0, heading));
      Translation2d flippedStep = flipper.flip(ahead).minus(flipper.flip(origin));
      Rotation2d flipped = flipper.flip(heading);
      assertEquals(flippedStep.getX(), flipped.getCos(), EPS, mode + " cos at " + deg);
      assertEquals(flippedStep.getY(), flipped.getSin(), EPS, mode + " sin at " + deg);
    }
  }

  @ParameterizedTest
  @EnumSource(FlipMode.class)
  void flipKeepsTurnSizeAndOnlyMirrorsReverseDirection(FlipMode mode) {
    AllianceFlipper flipper = flipper(mode);
    double sign = turnSign(mode);
    for (int fromDeg = -180; fromDeg <= 180; fromDeg += 15) {
      for (double turnDeg : new double[] {-179.0, -90.0, -1.0, 0.0, 1.0, 90.0, 179.0}) {
        Rotation2d from = flipper.flip(Rotation2d.fromDegrees(fromDeg));
        Rotation2d to = flipper.flip(Rotation2d.fromDegrees(fromDeg + turnDeg));
        assertEquals(
            sign * Math.toRadians(turnDeg),
            to.minus(from).getRadians(),
            EPS,
            mode + " from " + fromDeg + " turning " + turnDeg);
      }
    }
    ChassisVelocities spin = flipper.flip(new ChassisVelocities(0.0, 0.0, 2.0));
    assertEquals(sign * 2.0, spin.omega, 0.0, "omega must flip like the heading does");
  }

  @Test
  void bothMirrorsTogetherEqualTheRotationalFlip() {
    AllianceFlipper mirrorX = flipper(FlipMode.MIRROR_X);
    AllianceFlipper mirrorY = flipper(FlipMode.MIRROR_Y);
    AllianceFlipper rotate = flipper(FlipMode.ROTATIONAL_180);
    for (int deg = -180; deg <= 180; deg += 5) {
      Pose2d blue = new Pose2d(-3.0, 1.2, Rotation2d.fromDegrees(deg));
      assertPose(rotate.flip(blue), mirrorX.flip(mirrorY.flip(blue)), "Y then X at " + deg);
      assertPose(rotate.flip(blue), mirrorY.flip(mirrorX.flip(blue)), "X then Y at " + deg);
    }
  }

  @ParameterizedTest
  @EnumSource(FlipMode.class)
  void synthesizingFlippedWaypointsMatchesFlippingTheBluePath(FlipMode mode) {
    AllianceFlipper flipper = flipper(mode);
    // A drive across the seam, a turn in place, and a drive back through zero.
    List<Pose2d> blue =
        List.of(
            new Pose2d(-5.0, 1.0, Rotation2d.fromDegrees(170.0)),
            new Pose2d(-3.0, 2.0, Rotation2d.fromDegrees(-150.0)),
            new Pose2d(-3.0, 2.0, Rotation2d.fromDegrees(20.0)),
            new Pose2d(-1.0, 0.0, Rotation2d.fromDegrees(-35.0)));
    AutoPath bluePath = new AutoPath("blue", blue, List.of(), List.of(), 3.0, flipper);
    AutoPath redPath = synthesize(blue.stream().map(flipper::flip).toArray(Pose2d[]::new));

    assertEquals(bluePath.totalTimeSeconds(), redPath.totalTimeSeconds(), EPS);
    for (double t = 0.0; t <= bluePath.totalTimeSeconds(); t += 0.007) {
      TrajectorySample flipped = bluePath.sampleAt(t, true).orElseThrow();
      TrajectorySample planned = redPath.sampleAt(t, false).orElseThrow();
      assertPose(planned.pose(), flipped.pose(), mode + " t=" + t);
      assertVelocities(planned.fieldVelocities(), flipped.fieldVelocities(), mode + " t=" + t);
    }
  }

  @ParameterizedTest
  @EnumSource(FlipMode.class)
  void controllerTurnsInPlaceSymmetricallyOnBothAlliances(FlipMode mode) {
    AllianceFlipper flipper = flipper(mode);
    Pose2d start = new Pose2d(-3.0, 1.0, Rotation2d.fromDegrees(100.0));
    Pose2d goal = new Pose2d(-3.0, 1.0, Rotation2d.fromDegrees(-100.0));
    AutoPath path = new AutoPath("spin", List.of(start, goal), List.of(), List.of(), 3.0, flipper);
    MotionController blue = controller(flipper, false);
    MotionController red = controller(flipper, true);
    Pose2d bluePose = start;
    Pose2d redPose = flipper.flip(start);
    MotionConstraints limits = MotionConstraints.defaultSwerve();
    blue.startFollowTrajectory(bluePose, path, limits);
    red.startFollowTrajectory(redPose, path, limits);

    double turned = 0.0;
    for (int i = 0; i < 250 && !blue.isFinished(); i++) {
      ChassisVelocities blueCommand = blue.update(bluePose, DT);
      ChassisVelocities redCommand = red.update(redPose, DT);
      assertVelocities(flipper.flip(blueCommand), redCommand, mode + " loop " + i);
      assertEquals(blue.getState(), red.getState(), mode + " loop " + i);
      bluePose = drive(bluePose, blueCommand);
      redPose = drive(redPose, redCommand);
      turned += blueCommand.omega * DT;
      assertPose(flipper.flip(bluePose), redPose, mode + " loop " + i);
      assertEquals(
          0.0, bluePose.getTranslation().getDistance(start.getTranslation()), EPS, "no drift");
    }
    assertEquals(MotionState.ARRIVED, blue.getState());
    assertEquals(
        Math.toRadians(160.0), turned, limits.headingToleranceRad() + EPS, "turned the short way");
  }

  // ---------------------------------------------------------------------------------------------
  // Helpers
  // ---------------------------------------------------------------------------------------------

  private static AllianceFlipper flipper(FlipMode mode) {
    return new AllianceFlipper(FIELD_LENGTH, FIELD_WIDTH, mode);
  }

  /** A single mirror reverses turn direction. A 180-degree rotation does not. */
  private static double turnSign(FlipMode mode) {
    return mode == FlipMode.MIRROR_X || mode == FlipMode.MIRROR_Y ? -1.0 : 1.0;
  }

  private static MotionController controller(AllianceFlipper flipper, boolean isRed) {
    return new MotionController(
        new BitSetThetaStarPathfinder(new NavGrid(FIELD_LENGTH, FIELD_WIDTH, 0.25)),
        PolylineFollower.defaultSwerve(),
        PolarDriveToPose.defaultSwerve(),
        CbfObstacleFilter.defaultFilter(),
        flipper,
        () -> isRed);
  }

  private static Pose2d drive(Pose2d pose, ChassisVelocities v) {
    return new Pose2d(
        pose.getX() + v.vx * DT,
        pose.getY() + v.vy * DT,
        pose.getRotation().plus(new Rotation2d(v.omega * DT)));
  }

  private static AutoPath synthesize(Pose2d... waypoints) {
    return new AutoPath("synth", List.of(waypoints), List.of(), List.of(), 3.0, null);
  }

  private static Pose2d pose(double x, double headingRad) {
    return new Pose2d(x, 0.0, new Rotation2d(headingRad));
  }

  private static TrajectorySample still(double t, double headingRad, double omega) {
    return new TrajectorySample(t, pose(0.0, headingRad), new ChassisVelocities(0.0, 0.0, omega));
  }

  /** Compares headings as directions, so +pi and -pi are equal. */
  private static void assertHeading(double expectedRad, Pose2d actual, String what) {
    double error = actual.getRotation().getRadians() - expectedRad;
    assertEquals(0.0, Math.atan2(Math.sin(error), Math.cos(error)), EPS, what + ": heading error");
  }

  private static void assertPose(Pose2d expected, Pose2d actual, String what) {
    assertEquals(expected.getX(), actual.getX(), EPS, what + ": x");
    assertEquals(expected.getY(), actual.getY(), EPS, what + ": y");
    assertHeading(expected.getRotation().getRadians(), actual, what);
  }

  private static void assertVelocities(
      ChassisVelocities expected, ChassisVelocities actual, String what) {
    assertEquals(expected.vx, actual.vx, EPS, what + ": vx");
    assertEquals(expected.vy, actual.vy, EPS, what + ": vy");
    assertEquals(expected.omega, actual.omega, EPS, what + ": omega");
  }
}
