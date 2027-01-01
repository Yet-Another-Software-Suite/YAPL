// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Optional;
import java.util.SplittableRandom;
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
import org.wpilib.units.Units;
import yapl.core.AllianceFlipper;
import yapl.core.AllianceFlipper.FlipMode;
import yapl.core.FieldCoordinateSystem;
import yapl.core.MotionConstraints;
import yapl.core.MotionController;
import yapl.core.MotionController.MotionState;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.safety.CbfObstacleFilter;

/**
 * Regression suite for trajectory time-sampling monotonicity, boundary clamping, alliance-mirror
 * involution symmetry, and non-finite / empty-trajectory edge cases.
 */
class YaplTrajectorySamplingSymmetryTest {
  private static final double FIELD_LENGTH_METERS = 16.541;
  private static final double FIELD_WIDTH_METERS = 8.069;
  private static final double TOLERANCE = 1e-9;

  private static final String CHOREO_V3_JSON =
      """
      {
        "name": "symmetry_regression",
        "version": 3,
        "fieldCoordinateSystem": "CENTER_RED",
        "trajectory": {
          "sampleType": "Swerve",
          "waypoints": [0.0, 0.5, 1.0],
          "splits": [0],
          "samples": [
            { "t": 0.0,  "x": -5.0, "y": -2.0, "heading": 2.9,  "vx": 0.0, "vy": 0.0, "omega": 0.0, "ax": 4.0,  "ay": 1.6,  "alpha": 0.8 },
            { "t": 0.5,  "x": -4.5, "y": -1.8, "heading": 3.0,  "vx": 2.0, "vy": 0.8, "omega": 0.4, "ax": 0.0,  "ay": 0.0,  "alpha": 0.0 },
            { "t": 1.0,  "x": -4.0, "y": -1.6, "heading": -3.1, "vx": 0.0, "vy": 0.0, "omega": 0.0, "ax": -4.0, "ay": -1.6, "alpha": -0.8 }
          ]
        },
        "events": []
      }
      """;

  // ---------------------------------------------------------------------------
  // Monotonic time sampling
  // ---------------------------------------------------------------------------

  @Test
  void synthesizedAutoPathProducesStrictlyMonotonicSamplesAndMonotonicQueries() {
    List<Pose2d> waypoints =
        List.of(
            new Pose2d(-6.0, -2.0, Rotation2d.fromDegrees(170.0)),
            new Pose2d(-2.5, -0.5, Rotation2d.fromDegrees(-170.0)),
            new Pose2d(-2.5, -0.5, Rotation2d.fromDegrees(-90.0)), // in-place turn
            new Pose2d(1.0, 1.5, Rotation2d.fromDegrees(45.0)));
    AutoPath path = PathImporter.fromWaypoints("monotonic_synth", waypoints, 3.2);

    List<TrajectorySample> samples = path.samples();
    assertTrue(samples.size() > 2, "Synthesized path should have multiple samples");
    assertEquals(0.0, samples.get(0).timestampSeconds(), TOLERANCE);
    assertEquals(
        path.totalTimeSeconds(), samples.get(samples.size() - 1).timestampSeconds(), TOLERANCE);
    for (int i = 1; i < samples.size(); i++) {
      assertTrue(
          samples.get(i).timestampSeconds() > samples.get(i - 1).timestampSeconds(),
          "Synthesized sample timestamps must strictly increase at index " + i);
    }

    double total = path.totalTimeSeconds();
    for (boolean flipForRed : new boolean[] {false, true}) {
      double prevTime = Double.NEGATIVE_INFINITY;
      int steps = 250;
      for (int i = 0; i <= steps; i++) {
        double queryTime = -0.5 + (total + 1.0) * i / steps;
        TrajectorySample sample = path.sampleAt(queryTime, flipForRed).orElseThrow();
        assertSampleFinite(sample);
        assertTrue(
            sample.timestampSeconds() >= prevTime - 1e-12,
            "Sampled timestamp regressed at queryTime=" + queryTime);
        if (queryTime >= 0.0 && queryTime <= total) {
          assertEquals(queryTime, sample.timestampSeconds(), TOLERANCE);
        }
        prevTime = sample.timestampSeconds();
      }
    }
  }

  @Test
  void explicitSampleAutoPathInterpolatesMonotonicallyAcrossWrapAndZeroDtKnots() {
    // Monotonic in x, y, t, with a duplicate timestamp knot at t = 1.0 and heading crossing +-pi.
    List<TrajectorySample> explicit =
        List.of(
            new TrajectorySample(
                0.0,
                new Pose2d(-4.0, -1.0, Rotation2d.fromDegrees(170.0)),
                new ChassisVelocities(2.0, 1.0, 0.2)),
            new TrajectorySample(
                1.0,
                new Pose2d(-2.0, 0.0, Rotation2d.fromDegrees(-170.0)),
                new ChassisVelocities(2.0, 1.0, 0.2)),
            new TrajectorySample(
                1.0,
                new Pose2d(-2.0, 0.0, Rotation2d.fromDegrees(-170.0)),
                new ChassisVelocities(1.5, 0.5, 0.1)),
            new TrajectorySample(
                2.5,
                new Pose2d(1.0, 1.5, Rotation2d.fromDegrees(-130.0)),
                new ChassisVelocities(0.0, 0.0, 0.0)));
    AutoPath path = new AutoPath("explicit_monotonic", List.of(), explicit, List.of(), 3.0, null);

    double prevT = Double.NEGATIVE_INFINITY;
    double prevX = Double.NEGATIVE_INFINITY;
    double prevY = Double.NEGATIVE_INFINITY;
    for (int i = 0; i <= 100; i++) {
      double t = 2.5 * i / 100.0;
      TrajectorySample s = path.sampleAt(t, false).orElseThrow();
      assertSampleFinite(s);
      assertTrue(s.timestampSeconds() >= prevT, "Timestamp must be monotonic at t=" + t);
      assertTrue(s.pose().getX() >= prevX - TOLERANCE, "X must be monotonic at t=" + t);
      assertTrue(s.pose().getY() >= prevY - TOLERANCE, "Y must be monotonic at t=" + t);
      prevT = s.timestampSeconds();
      prevX = s.pose().getX();
      prevY = s.pose().getY();
    }

    // Halfway between 170 deg and -170 deg must cross +-180 deg, not 0 deg.
    TrajectorySample wrapMid = path.sampleAt(0.5, false).orElseThrow();
    assertEquals(
        0.0, wrapMid.pose().getRotation().minus(new Rotation2d(Math.PI)).getRadians(), 1e-9);
    assertEquals(-3.0, wrapMid.pose().getX(), TOLERANCE);
    assertEquals(-0.5, wrapMid.pose().getY(), TOLERANCE);

    // Exact duplicate-timestamp knot must stay finite without divide-by-zero.
    TrajectorySample knot = path.sampleAt(1.0, false).orElseThrow();
    assertSampleFinite(knot);
    assertEquals(-2.0, knot.pose().getX(), TOLERANCE);
  }

  @Test
  void choreoTrajectorySamplingIsMonotonicAndRejectsDecreasingTimestamps() {
    ChoreoTrajectory choreo = ChoreoTrajectory.parse(CHOREO_V3_JSON);
    AllianceFlipper flipper =
        new AllianceFlipper(FIELD_LENGTH_METERS, FIELD_WIDTH_METERS, FlipMode.ROTATIONAL_180);
    AutoPath asPath = choreo.toAutoPath(flipper);

    double prevHolonomicTime = Double.NEGATIVE_INFINITY;
    double prevPathTime = Double.NEGATIVE_INFINITY;
    double duration = choreo.trajectory().duration();
    for (int i = 0; i <= 50; i++) {
      double t = duration * i / 50.0;
      HolonomicSample hs = choreo.trajectory().sampleAt(t);
      assertTrue(Double.isFinite(hs.time));
      assertTrue(hs.time >= prevHolonomicTime - 1e-12);
      prevHolonomicTime = hs.time;

      TrajectorySample ps = asPath.sampleAt(t, false).orElseThrow();
      assertSampleFinite(ps);
      assertTrue(ps.timestampSeconds() >= prevPathTime - 1e-12);
      prevPathTime = ps.timestampSeconds();
    }

    String nonMonotonic = CHOREO_V3_JSON.replace("\"t\": 1.0,", "\"t\": 0.25,");
    assertThrows(IllegalArgumentException.class, () -> ChoreoTrajectory.parse(nonMonotonic));

    String nonZeroStart = CHOREO_V3_JSON.replace("\"t\": 0.0,", "\"t\": 0.1,");
    assertThrows(IllegalArgumentException.class, () -> ChoreoTrajectory.parse(nonZeroStart));
  }

  // ---------------------------------------------------------------------------
  // Start / end boundary clamping (t <= 0 and t >= totalTime)
  // ---------------------------------------------------------------------------

  @ParameterizedTest
  @EnumSource(FlipMode.class)
  void autoPathClampsStartAndEndBoundariesForBlueAndRed(FlipMode mode) {
    AllianceFlipper flipper = new AllianceFlipper(FIELD_LENGTH_METERS, FIELD_WIDTH_METERS, mode);
    AutoPath synthesized =
        PathImporter.fromWaypoints(
                "clamp_synth",
                List.of(
                    new Pose2d(-5.0, -1.5, Rotation2d.fromDegrees(25.0)),
                    new Pose2d(-1.0, 2.0, Rotation2d.fromDegrees(-110.0))),
                3.0)
            .withAllianceFlipper(flipper);

    AutoPath offsetExplicit =
        new AutoPath(
            "clamp_offset",
            List.of(),
            List.of(
                new TrajectorySample(
                    0.25,
                    new Pose2d(-3.0, 1.0, Rotation2d.fromDegrees(40.0)),
                    new ChassisVelocities(1.0, -0.5, 0.2)),
                new TrajectorySample(
                    1.75,
                    new Pose2d(2.0, -1.0, Rotation2d.fromDegrees(-60.0)),
                    new ChassisVelocities(0.5, 0.25, -0.1))),
            List.of(),
            3.0,
            flipper);

    for (AutoPath path : List.of(synthesized, offsetExplicit)) {
      double firstTime = path.samples().get(0).timestampSeconds();
      double totalTime = path.totalTimeSeconds();
      assertTrue(totalTime > firstTime);

      for (boolean flipForRed : new boolean[] {false, true}) {
        TrajectorySample expectedStart = path.sampleAt(0.0, flipForRed).orElseThrow();
        TrajectorySample expectedEnd = path.sampleAt(totalTime, flipForRed).orElseThrow();

        assertPoseEquals(expectedStart.pose(), path.initialPose(flipForRed).orElseThrow());
        assertPoseEquals(expectedEnd.pose(), path.finalPose(flipForRed).orElseThrow());

        double[] startBoundaryQueries = {
          -Double.MAX_VALUE, -1e6, -10.0, -1e-9, -0.0, 0.0, firstTime
        };
        for (double t : startBoundaryQueries) {
          TrajectorySample clamped = path.sampleAt(t, flipForRed).orElseThrow();
          assertEquals(firstTime, clamped.timestampSeconds(), TOLERANCE);
          assertSampleEquals(expectedStart, clamped);
        }

        double[] endBoundaryQueries = {
          totalTime, totalTime + 1e-9, totalTime + 0.5, 1e6, Double.MAX_VALUE
        };
        for (double t : endBoundaryQueries) {
          TrajectorySample clamped = path.sampleAt(t, flipForRed).orElseThrow();
          assertEquals(totalTime, clamped.timestampSeconds(), TOLERANCE);
          assertSampleEquals(expectedEnd, clamped);
        }
      }
    }
  }

  @Test
  void singleSampleAndIdenticalWaypointPathsClampAllFiniteTimes() {
    AllianceFlipper flipper =
        new AllianceFlipper(FIELD_LENGTH_METERS, FIELD_WIDTH_METERS, FlipMode.MIRROR_X);
    TrajectorySample onlySample =
        new TrajectorySample(
            0.75,
            new Pose2d(2.25, -1.1, Rotation2d.fromDegrees(123.0)),
            new ChassisVelocities(0.4, -0.2, 0.3));
    AutoPath singleSamplePath =
        new AutoPath("single_sample", List.of(), List.of(onlySample), List.of(), 2.0, flipper);

    Pose2d stationaryPose = new Pose2d(-2.5, 1.25, Rotation2d.fromDegrees(-35.0));
    AutoPath identicalWaypoints =
        new AutoPath(
            "identical_waypoints",
            List.of(stationaryPose, stationaryPose),
            List.of(),
            List.of(),
            2.0,
            flipper);
    assertEquals(0.0, identicalWaypoints.totalTimeSeconds(), TOLERANCE);

    for (AutoPath path : List.of(singleSamplePath, identicalWaypoints)) {
      for (boolean flipForRed : new boolean[] {false, true}) {
        TrajectorySample expected = path.sampleAt(0.0, flipForRed).orElseThrow();
        assertPoseEquals(expected.pose(), path.initialPose(flipForRed).orElseThrow());
        assertPoseEquals(expected.pose(), path.finalPose(flipForRed).orElseThrow());
        for (double t : new double[] {-100.0, -1e-6, 0.0, 0.5, 0.75, 100.0}) {
          assertSampleEquals(expected, path.sampleAt(t, flipForRed).orElseThrow());
        }
      }
    }
  }

  @Test
  void choreoTrajectoryAndConvertedAutoPathClampAtStartAndEndBoundaries() {
    ChoreoTrajectory choreo = ChoreoTrajectory.parse(CHOREO_V3_JSON);
    AllianceFlipper flipper =
        new AllianceFlipper(FIELD_LENGTH_METERS, FIELD_WIDTH_METERS, FlipMode.ROTATIONAL_180);
    AutoPath path = choreo.toAutoPath(flipper);
    double total = path.totalTimeSeconds();

    HolonomicSample hStart = choreo.trajectory().start();
    HolonomicSample hEnd = choreo.trajectory().sampleAt(choreo.trajectory().duration());
    assertPoseEquals(hStart.pose, choreo.trajectory().sampleAt(-2.0).pose);
    assertPoseEquals(hStart.pose, choreo.trajectory().sampleAt(0.0).pose);
    assertPoseEquals(hEnd.pose, choreo.trajectory().sampleAt(total + 5.0).pose);

    for (boolean flipForRed : new boolean[] {false, true}) {
      TrajectorySample start = path.sampleAt(0.0, flipForRed).orElseThrow();
      TrajectorySample end = path.sampleAt(total, flipForRed).orElseThrow();
      assertSampleEquals(start, path.sampleAt(-5.0, flipForRed).orElseThrow());
      assertSampleEquals(end, path.sampleAt(total + 5.0, flipForRed).orElseThrow());
    }
  }

  // ---------------------------------------------------------------------------
  // Red / Blue alliance mirror involution (double-flip restores within 1e-9)
  // ---------------------------------------------------------------------------

  @ParameterizedTest
  @EnumSource(FlipMode.class)
  void allianceFlipperInvolutionRestoresPoseVelocityAndAccelWithin1e9(FlipMode mode) {
    for (FieldCoordinateSystem system : FieldCoordinateSystem.values()) {
      AllianceFlipper doubleFlipper =
          new AllianceFlipper(FIELD_LENGTH_METERS, FIELD_WIDTH_METERS, mode, system);
      AllianceFlipper measureFlipper =
          new AllianceFlipper(
              Units.Meters.of(FIELD_LENGTH_METERS),
              Units.Meters.of(FIELD_WIDTH_METERS),
              mode,
              system);

      List<Pose2d> edgePoses =
          List.of(
              new Pose2d(0.0, 0.0, new Rotation2d()),
              new Pose2d(0.0, 0.0, new Rotation2d(Math.PI)),
              new Pose2d(0.0, 0.0, new Rotation2d(-Math.PI)),
              new Pose2d(FIELD_LENGTH_METERS, FIELD_WIDTH_METERS, Rotation2d.fromDegrees(90.0)),
              new Pose2d(
                  -0.5 * FIELD_LENGTH_METERS,
                  -0.5 * FIELD_WIDTH_METERS,
                  Rotation2d.fromDegrees(-90.0)),
              new Pose2d(3.14159, -2.71828, Rotation2d.fromDegrees(179.999)),
              new Pose2d(-6.25, 3.75, Rotation2d.fromDegrees(-179.999)));

      for (AllianceFlipper flipper : List.of(doubleFlipper, measureFlipper)) {
        for (Pose2d pose : edgePoses) {
          Pose2d twice = flipper.flip(flipper.flip(pose));
          assertPoseEquals(pose, twice);

          Translation2d twiceTrans = flipper.flip(flipper.flip(pose.getTranslation()));
          assertEquals(pose.getX(), twiceTrans.getX(), TOLERANCE);
          assertEquals(pose.getY(), twiceTrans.getY(), TOLERANCE);

          Rotation2d twiceRot = flipper.flip(flipper.flip(pose.getRotation()));
          assertEquals(0.0, pose.getRotation().minus(twiceRot).getRadians(), TOLERANCE);
        }

        SplittableRandom rng =
            new SplittableRandom(20270501L + mode.ordinal() * 31L + system.ordinal());
        double minX = system.minX(FIELD_LENGTH_METERS);
        double minY = system.minY(FIELD_WIDTH_METERS);
        for (int i = 0; i < 200; i++) {
          Pose2d originalPose =
              new Pose2d(
                  rng.nextDouble(minX, minX + FIELD_LENGTH_METERS),
                  rng.nextDouble(minY, minY + FIELD_WIDTH_METERS),
                  Rotation2d.fromRadians(rng.nextDouble(-Math.PI, Math.PI)));
          assertPoseEquals(originalPose, flipper.flip(flipper.flip(originalPose)));

          ChassisVelocities originalVel =
              new ChassisVelocities(
                  rng.nextDouble(-5.0, 5.0),
                  rng.nextDouble(-5.0, 5.0),
                  rng.nextDouble(-10.0, 10.0));
          assertVelocitiesEquals(originalVel, flipper.flip(flipper.flip(originalVel)));

          ChassisAccelerations originalAcc =
              new ChassisAccelerations(
                  rng.nextDouble(-8.0, 8.0),
                  rng.nextDouble(-8.0, 8.0),
                  rng.nextDouble(-15.0, 15.0));
          ChassisAccelerations twiceAcc = flipper.flip(flipper.flip(originalAcc));
          assertEquals(originalAcc.ax, twiceAcc.ax, TOLERANCE);
          assertEquals(originalAcc.ay, twiceAcc.ay, TOLERANCE);
          assertEquals(originalAcc.alpha, twiceAcc.alpha, TOLERANCE);
        }
      }
    }
  }

  @Test
  void fieldCoordinateSystemConversionsAndFlipsAreInvolutionsWithin1e9() {
    SplittableRandom rng = new SplittableRandom(20270601L);
    for (int i = 0; i < 100; i++) {
      Pose2d pose =
          new Pose2d(
              rng.nextDouble(-8.0, 16.0),
              rng.nextDouble(-4.0, 8.0),
              Rotation2d.fromRadians(rng.nextDouble(-Math.PI, Math.PI)));

      Pose2d viaCenter =
          FieldCoordinateSystem.centerRedToBlueWall(
              FieldCoordinateSystem.blueWallToCenterRed(
                  pose, FIELD_LENGTH_METERS, FIELD_WIDTH_METERS),
              FIELD_LENGTH_METERS,
              FIELD_WIDTH_METERS);
      assertPoseEquals(pose, viaCenter);

      Pose2d viaBlue =
          FieldCoordinateSystem.blueWallToCenterRed(
              FieldCoordinateSystem.centerRedToBlueWall(
                  pose, FIELD_LENGTH_METERS, FIELD_WIDTH_METERS),
              FIELD_LENGTH_METERS,
              FIELD_WIDTH_METERS);
      assertPoseEquals(pose, viaBlue);

      for (FieldCoordinateSystem system : FieldCoordinateSystem.values()) {
        for (FlipMode mode : List.of(FlipMode.ROTATIONAL_180, FlipMode.MIRROR_X)) {
          Pose2d once = system.flipPose(pose, mode, FIELD_LENGTH_METERS, FIELD_WIDTH_METERS);
          Pose2d twice = system.flipPose(once, mode, FIELD_LENGTH_METERS, FIELD_WIDTH_METERS);
          assertPoseEquals(pose, twice);
        }
      }

      ChassisVelocities vel =
          new ChassisVelocities(
              rng.nextDouble(-5.0, 5.0), rng.nextDouble(-5.0, 5.0), rng.nextDouble(-8.0, 8.0));
      assertVelocitiesEquals(
          vel,
          FieldCoordinateSystem.rotateFieldVelocities180(
              FieldCoordinateSystem.rotateFieldVelocities180(vel)));
    }
  }

  @ParameterizedTest
  @EnumSource(FlipMode.class)
  void autoPathRedBlueSamplingAndDoubleFlipRestoreOriginalPoseWithin1e9(FlipMode mode) {
    for (FieldCoordinateSystem system : FieldCoordinateSystem.values()) {
      AllianceFlipper flipper =
          new AllianceFlipper(FIELD_LENGTH_METERS, FIELD_WIDTH_METERS, mode, system);
      List<Pose2d> waypoints =
          system == FieldCoordinateSystem.CENTER_RED
              ? List.of(
                  new Pose2d(-6.0, -2.5, Rotation2d.fromDegrees(20.0)),
                  new Pose2d(-2.0, 1.0, Rotation2d.fromDegrees(155.0)),
                  new Pose2d(1.5, -0.75, Rotation2d.fromDegrees(-145.0)))
              : List.of(
                  new Pose2d(2.0, 1.5, Rotation2d.fromDegrees(20.0)),
                  new Pose2d(6.0, 5.0, Rotation2d.fromDegrees(155.0)),
                  new Pose2d(9.5, 3.25, Rotation2d.fromDegrees(-145.0)));

      AutoPath bluePath =
          new AutoPath("involution_path", waypoints, List.of(), List.of(), 3.0, flipper);

      // Build an equivalent Red-stored path by flipping all samples once.
      List<TrajectorySample> flippedSamples =
          bluePath.samples().stream().map(s -> AutoPath.flipSample(s, flipper)).toList();
      AutoPath redStoredPath =
          new AutoPath("involution_path_red", List.of(), flippedSamples, List.of(), 3.0, flipper);

      double total = bluePath.totalTimeSeconds();
      double[] times = {-1.0, 0.0, 0.17 * total, 0.5 * total, 0.83 * total, total, total + 1.0};
      for (double t : times) {
        TrajectorySample blue = bluePath.sampleAt(t, false).orElseThrow();
        TrajectorySample red = bluePath.sampleAt(t, true).orElseThrow();

        // Flipping the Red sample a second time restores the Blue sample within 1e-9.
        TrajectorySample restoredDirect = AutoPath.flipSample(red, flipper);
        assertSampleEquals(blue, restoredDirect);

        // Sampling the Red-stored path with flipForRed=true also restores the Blue sample.
        TrajectorySample restoredViaPath = redStoredPath.sampleAt(t, true).orElseThrow();
        assertSampleEquals(blue, restoredViaPath);
      }
    }
  }

  @ParameterizedTest
  @EnumSource(FlipMode.class)
  void choreoTrajectoryAndBlueOriginSamplerDoubleFlipRestoreOriginalWithin1e9(FlipMode mode) {
    AllianceFlipper flipper = new AllianceFlipper(FIELD_LENGTH_METERS, FIELD_WIDTH_METERS, mode);
    ChoreoTrajectory original = ChoreoTrajectory.parse(CHOREO_V3_JSON);
    ChoreoTrajectory twiceFlipped = original.flip(flipper).flip(flipper);

    double duration = original.trajectory().duration();
    for (int i = 0; i <= 25; i++) {
      double t = duration * i / 25.0;
      HolonomicSample expected = original.trajectory().sampleAt(t);
      HolonomicSample actual = twiceFlipped.trajectory().sampleAt(t);
      assertPoseEquals(expected.pose, actual.pose);
      assertVelocitiesEquals(expected.velocity, actual.velocity);
      assertEquals(expected.acceleration.ax, actual.acceleration.ax, TOLERANCE);
      assertEquals(expected.acceleration.ay, actual.acceleration.ay, TOLERANCE);
      assertEquals(expected.acceleration.alpha, actual.acceleration.alpha, TOLERANCE);
    }

    TrajectorySource functionalSource =
        PathImporter.fromBlueOriginSampler(
            duration,
            flipper,
            t -> {
              if (!Double.isFinite(t)) {
                return Optional.empty();
              }
              double clamped = Math.clamp(t, 0.0, duration);
              HolonomicSample hs = original.trajectory().sampleAt(clamped);
              return Optional.of(new TrajectorySample(hs.time, hs.pose, hs.velocity));
            });

    for (double t : new double[] {-0.5, 0.0, 0.33, 0.77, duration, duration + 2.0}) {
      TrajectorySample blue = functionalSource.sampleAt(t, false).orElseThrow();
      TrajectorySample red = functionalSource.sampleAt(t, true).orElseThrow();
      assertSampleEquals(blue, AutoPath.flipSample(red, flipper));
    }
  }

  // ---------------------------------------------------------------------------
  // NaN / non-finite / empty-trajectory edge cases
  // ---------------------------------------------------------------------------

  @ParameterizedTest
  @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
  void autoPathReturnsEmptyOnNonFiniteTimestampsForBlueAndRed(double badTimestamp) {
    AutoPath synthesized =
        PathImporter.fromWaypoints(
            "non_finite_synth",
            List.of(
                new Pose2d(-3.0, -1.0, new Rotation2d()),
                new Pose2d(2.0, 1.0, Rotation2d.fromDegrees(45.0))),
            3.0);
    AutoPath explicit =
        new AutoPath(
            "non_finite_explicit",
            List.of(),
            List.of(
                new TrajectorySample(
                    0.0, new Pose2d(0.0, 0.0, new Rotation2d()), new ChassisVelocities()),
                new TrajectorySample(
                    1.0, new Pose2d(1.0, 0.0, new Rotation2d()), new ChassisVelocities())),
            List.of(),
            3.0,
            null);

    for (AutoPath path : List.of(synthesized, explicit)) {
      assertTrue(path.sampleAt(badTimestamp, false).isEmpty());
      assertTrue(path.sampleAt(badTimestamp, true).isEmpty());
    }
  }

  @Test
  void trajectoryConstructorsAndImportersRejectEmptyAndNonFiniteInputs() {
    Pose2d origin = new Pose2d(0.0, 0.0, new Rotation2d());
    Pose2d goal = new Pose2d(2.0, 0.0, new Rotation2d());
    ChassisVelocities zeroVel = new ChassisVelocities();

    // TrajectorySample rejects NaN, infinities, and negative timestamps.
    for (double badTime :
        new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY, -1e-9}) {
      assertThrows(
          IllegalArgumentException.class, () -> new TrajectorySample(badTime, origin, zeroVel));
    }
    assertThrows(NullPointerException.class, () -> new TrajectorySample(0.0, null, zeroVel));
    assertThrows(NullPointerException.class, () -> new TrajectorySample(0.0, origin, null));

    // AutoPath rejects empty trajectories (empty samples + <2 waypoints) and non-finite speeds.
    assertThrows(
        IllegalArgumentException.class,
        () -> new AutoPath("empty", List.of(), List.of(), List.of(), 3.0, null));
    assertThrows(
        IllegalArgumentException.class,
        () -> new AutoPath("one_wp", List.of(origin), List.of(), List.of(), 3.0, null));
    for (double badParam :
        new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY, 0.0, -2.0}) {
      assertThrows(
          IllegalArgumentException.class,
          () ->
              new AutoPath(
                  "bad_speed", List.of(origin, goal), List.of(), List.of(), badParam, null));
      assertThrows(
          IllegalArgumentException.class,
          () ->
              new AutoPath(
                  "bad_accel", List.of(origin, goal), List.of(), List.of(), 3.0, badParam, null));
    }

    // AllianceFlipper rejects non-finite or non-positive field dimensions.
    for (double badDim :
        new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY, 0.0, -1.0}) {
      assertThrows(
          IllegalArgumentException.class,
          () -> new AllianceFlipper(badDim, FIELD_WIDTH_METERS, FlipMode.ROTATIONAL_180));
      assertThrows(
          IllegalArgumentException.class,
          () -> new AllianceFlipper(FIELD_LENGTH_METERS, badDim, FlipMode.ROTATIONAL_180));
    }

    // PathImporter rejects non-finite/negative durations and empty JSON payloads.
    AllianceFlipper flipper =
        new AllianceFlipper(FIELD_LENGTH_METERS, FIELD_WIDTH_METERS, FlipMode.ROTATIONAL_180);
    for (double badDuration :
        new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY, -0.1}) {
      assertThrows(
          IllegalArgumentException.class,
          () -> PathImporter.fromBlueOriginSampler(badDuration, flipper, t -> Optional.empty()));
    }
    for (String emptyJson :
        List.of(
            "[]",
            "{\"samples\": []}",
            "{\"trajectory\": {\"samples\": []}}",
            "{\"waypoints\": []}",
            "{\"waypoints\": [{\"x\": 1.0, \"y\": 2.0}]}")) {
      assertThrows(
          IllegalArgumentException.class, () -> PathImporter.importPathJson(emptyJson, "empty"));
    }

    // ChoreoTrajectory rejects empty sample arrays.
    String emptyChoreo =
        """
        {
          "name": "empty",
          "version": 3,
          "trajectory": {
            "sampleType": "Swerve",
            "waypoints": [],
            "splits": [],
            "samples": []
          },
          "events": []
        }
        """;
    assertThrows(IllegalArgumentException.class, () -> ChoreoTrajectory.parse(emptyChoreo));
  }

  @Test
  void emptyTrajectorySourceHandlesSamplingAndMotionControllerSafely() {
    AllianceFlipper flipper =
        new AllianceFlipper(FIELD_LENGTH_METERS, FIELD_WIDTH_METERS, FlipMode.ROTATIONAL_180);
    TrajectorySource zeroTimeEmpty =
        PathImporter.fromBlueOriginSampler(0.0, flipper, t -> Optional.empty());
    TrajectorySource positiveTimeEmpty =
        PathImporter.fromBlueOriginSampler(2.0, flipper, t -> Optional.empty());

    for (TrajectorySource empty : List.of(zeroTimeEmpty, positiveTimeEmpty)) {
      for (boolean flipForRed : new boolean[] {false, true}) {
        assertTrue(empty.initialPose(flipForRed).isEmpty());
        assertTrue(empty.finalPose(flipForRed).isEmpty());
        for (double t :
            new double[] {
              Double.NaN, Double.NEGATIVE_INFINITY, -1.0, 0.0, 1.0, Double.POSITIVE_INFINITY
            }) {
          assertTrue(empty.sampleAt(t, flipForRed).isEmpty());
        }
      }
    }

    NavGrid grid = new NavGrid(FIELD_LENGTH_METERS, FIELD_WIDTH_METERS, 0.25);
    MotionController controller =
        new MotionController(
            new BitSetThetaStarPathfinder(grid),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            flipper,
            () -> false);
    Pose2d startPose = new Pose2d(-2.0, 0.5, Rotation2d.fromDegrees(30.0));

    // Zero-duration empty trajectory transitions immediately to ARRIVED with zero output.
    assertEquals(
        MotionState.ARRIVED,
        controller.startFollowTrajectory(
            startPose, zeroTimeEmpty, MotionConstraints.defaultSwerve()));
    assertPoseEquals(startPose, controller.getActiveGoal());
    assertVelocitiesEquals(new ChassisVelocities(), controller.update(startPose, 0.02));
    assertVelocitiesEquals(new ChassisVelocities(), controller.update(startPose, Double.NaN));

    // Positive-duration trajectory whose sampler returns empty fails closed to ARRIVED.
    assertEquals(
        MotionState.FOLLOWING_TRAJECTORY,
        controller.startFollowTrajectory(
            startPose, positiveTimeEmpty, MotionConstraints.defaultSwerve()));
    assertFalse(controller.isFinished());
    ChassisVelocities nanDtCmd = controller.update(startPose, Double.NaN);
    assertVelocitiesEquals(new ChassisVelocities(), nanDtCmd);
    ChassisVelocities emptySampleCmd = controller.update(startPose, 0.02);
    assertVelocitiesEquals(new ChassisVelocities(), emptySampleCmd);
    assertEquals(MotionState.ARRIVED, controller.getState());
    assertTrue(controller.isFinished());
  }

  // ---------------------------------------------------------------------------
  // Assertion helpers
  // ---------------------------------------------------------------------------

  private static void assertSampleFinite(TrajectorySample sample) {
    assertTrue(Double.isFinite(sample.timestampSeconds()), "timestamp must be finite");
    assertTrue(Double.isFinite(sample.pose().getX()), "pose x must be finite");
    assertTrue(Double.isFinite(sample.pose().getY()), "pose y must be finite");
    assertTrue(
        Double.isFinite(sample.pose().getRotation().getRadians()), "pose heading must be finite");
    assertTrue(Double.isFinite(sample.fieldVelocities().vx), "vx must be finite");
    assertTrue(Double.isFinite(sample.fieldVelocities().vy), "vy must be finite");
    assertTrue(Double.isFinite(sample.fieldVelocities().omega), "omega must be finite");
  }

  private static void assertPoseEquals(Pose2d expected, Pose2d actual) {
    assertEquals(expected.getX(), actual.getX(), TOLERANCE);
    assertEquals(expected.getY(), actual.getY(), TOLERANCE);
    assertEquals(0.0, actual.getRotation().minus(expected.getRotation()).getRadians(), TOLERANCE);
  }

  private static void assertVelocitiesEquals(ChassisVelocities expected, ChassisVelocities actual) {
    assertEquals(expected.vx, actual.vx, TOLERANCE);
    assertEquals(expected.vy, actual.vy, TOLERANCE);
    assertEquals(expected.omega, actual.omega, TOLERANCE);
  }

  private static void assertSampleEquals(TrajectorySample expected, TrajectorySample actual) {
    assertEquals(expected.timestampSeconds(), actual.timestampSeconds(), TOLERANCE);
    assertPoseEquals(expected.pose(), actual.pose());
    assertVelocitiesEquals(expected.fieldVelocities(), actual.fieldVelocities());
  }
}
