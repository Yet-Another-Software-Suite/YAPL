// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.stream.Stream;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.MethodSource;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.AllianceFlipper;
import yapl.core.AllianceFlipper.FlipMode;
import yapl.core.FieldCoordinateSystem;
import yapl.core.MotionConstraints;
import yapl.core.trajectory.YaplPathConstraintValidator.ConstraintEnvelope;
import yapl.core.trajectory.YaplPathConstraintValidator.ValidationReport;

class YaplPathConstraintValidatorTest {
  private static final double FIELD_L = 16.541;
  private static final double FIELD_W = 8.069;
  private static final double MAX_SPEED = 4.5;
  private static final double MAX_ACCEL = 6.0;
  private static final double DT = 0.02;

  /** 4.5 m/s and 6 m/s^2 on the welded field with center-of-field poses. */
  private static final ConstraintEnvelope ENVELOPE =
      ConstraintEnvelope.onDefaultField(MAX_SPEED, MAX_ACCEL);

  // ---------------------------------------------------------------- nominal paths

  @Test
  void nominalTrapezoidPathInsideEveryLimitIsValidWithNoViolations() {
    List<TrajectorySample> path = trapezoidPath();
    assertTrue(path.size() > 100, "fixture should be a dense path");

    ValidationReport report = YaplPathConstraintValidator.validate(path, ENVELOPE);

    assertTrue(report.valid(), () -> "unexpected violations: " + report.violations());
    assertEquals(List.of(), report.violations());
  }

  @Test
  void singleStationarySampleIsAValidPath() {
    ValidationReport report =
        YaplPathConstraintValidator.validate(
            List.of(sample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)), ENVELOPE);
    assertTrue(report.valid(), () -> report.violations().toString());
  }

  @Test
  void autoPathSynthesizedFromTwoWaypointsPassesTheDefaultSwerveEnvelope() {
    double cruise = 3.0;
    AutoPath path =
        new AutoPath(
            "straight",
            List.of(
                new Pose2d(-6.0, -1.0, new Rotation2d()), new Pose2d(5.0, 2.0, new Rotation2d())),
            List.of(),
            List.of(),
            cruise,
            null);

    // Checked against the robot limits (4.5 m/s, 6 m/s^2), not the 3 m/s^2 the path was timed
    // with: AutoPath's final braking samples average up to about 3.03 m/s^2 between samples.
    MotionConstraints robot = MotionConstraints.defaultSwerve();
    ValidationReport report =
        YaplPathConstraintValidator.validate(
            path.samples(),
            ConstraintEnvelope.onDefaultField(robot.maxLinearMps(), robot.maxLinearAccelMps2()));

    assertTrue(report.valid(), () -> "unexpected violations: " + report.violations());
  }

  @Test
  void speedAccelAndPoseExactlyOnTheLimitsAreAccepted() {
    double edgeX = FIELD_L / 2.0;
    double edgeY = -FIELD_W / 2.0;
    // 0 -> 4.5 m/s in 0.75 s is exactly 6 m/s^2; both poses sit on the field edge.
    List<TrajectorySample> path =
        List.of(
            sample(0.0, edgeX, edgeY, 0.0, 0.0, 0.0, 0.0),
            sample(0.75, edgeX, edgeY, 0.0, 0.0, MAX_SPEED, 0.0));

    ValidationReport report = YaplPathConstraintValidator.validate(path, ENVELOPE);

    assertTrue(report.valid(), () -> report.violations().toString());
  }

  // ---------------------------------------------------------------- empty and null input

  @Test
  void emptySampleListIsRejectedWithOneViolation() {
    ValidationReport report = YaplPathConstraintValidator.validate(List.of(), ENVELOPE);

    assertFalse(report.valid());
    assertEquals(1, report.violations().size());
    assertTrue(report.violations().get(0).contains("no samples"), report.violations()::toString);
  }

  @Test
  void nullSampleInsideTheListIsReportedByIndexInsteadOfThrowing() {
    List<TrajectorySample> path = new ArrayList<>();
    path.add(sample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0));
    path.add(null);
    path.add(sample(0.04, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0));

    ValidationReport report = YaplPathConstraintValidator.validate(path, ENVELOPE);

    assertEquals(List.of("sample 1 is null"), report.violations());
  }

  @Test
  void nullSampleListOrEnvelopeThrowsNullPointerException() {
    assertThrows(
        NullPointerException.class, () -> YaplPathConstraintValidator.validate(null, ENVELOPE));
    assertThrows(
        NullPointerException.class,
        () -> YaplPathConstraintValidator.validate(trapezoidPath(), null));
  }

  // ---------------------------------------------------------------- timestamps

  @Test
  void duplicateTimestampIsRejectedAsNotStrictlyMonotonic() {
    List<TrajectorySample> path =
        List.of(
            sample(0.00, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            sample(0.02, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            sample(0.02, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0));

    ValidationReport report = YaplPathConstraintValidator.validate(path, ENVELOPE);

    assertFalse(report.valid());
    assertEquals(1, report.violations().size(), report.violations()::toString);
    String message = report.violations().get(0);
    assertTrue(message.startsWith("sample 2 "), message);
    assertTrue(message.contains("not after sample 1"), message);
  }

  @Test
  void timestampThatGoesBackwardsIsRejectedWithoutAFalseAccelerationViolation() {
    // The speed jump between samples 1 and 2 would be a huge acceleration if dt were used.
    List<TrajectorySample> path =
        List.of(
            sample(0.00, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            sample(0.50, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            sample(0.40, 0.0, 0.0, 0.0, 3.0, 0.0, 0.0),
            sample(1.00, 0.0, 0.0, 0.0, 3.0, 0.0, 0.0));

    ValidationReport report = YaplPathConstraintValidator.validate(path, ENVELOPE);

    assertFalse(report.valid());
    assertEquals(1, report.violations().size(), report.violations()::toString);
    assertTrue(report.violations().get(0).contains("timestamps must strictly increase"));
    assertTrue(report.violations().get(0).startsWith("sample 2 "));
  }

  // ---------------------------------------------------------------- NaN and infinity

  static Stream<Arguments> nonFiniteFields() {
    List<Arguments> cases = new ArrayList<>();
    for (String field : List.of("x", "y", "heading", "vx", "vy", "omega")) {
      for (double bad :
          new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
        cases.add(Arguments.of(field, bad));
      }
    }
    return cases.stream();
  }

  @ParameterizedTest(name = "{0} = {1} is rejected")
  @MethodSource("nonFiniteFields")
  void nonFiniteValueInAnyPoseOrVelocityFieldIsRejectedExactlyOnce(String field, double bad) {
    List<TrajectorySample> path = new ArrayList<>(trapezoidPath());
    int index = path.size() / 2;
    path.set(index, withField(path.get(index), field, bad));

    ValidationReport report = YaplPathConstraintValidator.validate(path, ENVELOPE);

    assertFalse(report.valid());
    // Exactly one: the bad value must not also show up as a speed, accel or field violation.
    assertEquals(1, report.violations().size(), report.violations()::toString);
    String message = report.violations().get(0);
    assertTrue(message.startsWith("sample " + index + " "), message);
    assertTrue(message.contains("non-finite " + field), message);
  }

  @Test
  void severalNonFiniteFieldsInOneSampleAreListedInOneMessage() {
    List<TrajectorySample> path =
        List.of(
            sample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            sample(
                0.02,
                Double.NaN,
                Double.POSITIVE_INFINITY,
                0.0,
                Double.NaN,
                0.0,
                Double.NEGATIVE_INFINITY));

    ValidationReport report = YaplPathConstraintValidator.validate(path, ENVELOPE);

    assertEquals(1, report.violations().size(), report.violations()::toString);
    String message = report.violations().get(0);
    assertTrue(
        message.contains("x=NaN")
            && message.contains("y=Infinity")
            && message.contains("vx=NaN")
            && message.contains("omega=-Infinity"),
        message);
  }

  // ---------------------------------------------------------------- speed and acceleration

  @Test
  void constantSpeedAboveTheMaxIsReportedForEverySampleWithoutAccelViolations() {
    List<TrajectorySample> path = new ArrayList<>();
    for (int i = 0; i < 5; i++) {
      double t = i * DT;
      path.add(sample(t, -2.0 + 5.0 * t, 0.0, 0.0, 5.0, 0.0, 0.0));
    }

    ValidationReport report = YaplPathConstraintValidator.validate(path, ENVELOPE);

    assertFalse(report.valid());
    assertEquals(5, report.violations().size(), report.violations()::toString);
    for (String message : report.violations()) {
      assertTrue(message.contains("linear speed 5.000000 m/s is above the max 4.500000"), message);
    }
  }

  @Test
  void diagonalSpeedIsMeasuredAsVectorMagnitudeNotPerAxis() {
    // Each axis is 3.3 m/s (under 4.5), but the robot moves at hypot(3.3, 3.3) = 4.667 m/s.
    ValidationReport report =
        YaplPathConstraintValidator.validate(
            List.of(sample(0.0, 0.0, 0.0, 0.0, 3.3, 3.3, 0.0)), ENVELOPE);

    assertFalse(report.valid());
    assertEquals(1, report.violations().size());
    assertTrue(report.violations().get(0).contains("linear speed 4.666905"));
  }

  @Test
  void speedJumpFasterThanTheMaxAccelIsReportedForThatPairOfSamples() {
    // 0 -> 1 m/s in 0.1 s is 10 m/s^2, above 6 m/s^2, while the speed stays legal.
    List<TrajectorySample> path =
        List.of(
            sample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            sample(0.1, 0.05, 0.0, 0.0, 1.0, 0.0, 0.0),
            sample(0.2, 0.15, 0.0, 0.0, 1.0, 0.0, 0.0));

    ValidationReport report = YaplPathConstraintValidator.validate(path, ENVELOPE);

    assertFalse(report.valid());
    assertEquals(1, report.violations().size(), report.violations()::toString);
    String message = report.violations().get(0);
    assertTrue(message.startsWith("samples 0-1 "), message);
    assertTrue(message.contains("linear acceleration 10.000000 m/s^2"), message);
  }

  @Test
  void turningAtConstantSpeedCountsTowardTheAccelerationLimit() {
    // 3 m/s along +X, then 3 m/s along +Y 0.5 s later: |dv| = 4.243 m/s, so 8.485 m/s^2.
    List<TrajectorySample> path =
        List.of(
            sample(0.0, 0.0, 0.0, 0.0, 3.0, 0.0, 0.0), sample(0.5, 1.0, 0.5, 0.0, 0.0, 3.0, 0.0));

    ValidationReport report = YaplPathConstraintValidator.validate(path, ENVELOPE);

    assertEquals(1, report.violations().size(), report.violations()::toString);
    assertTrue(report.violations().get(0).contains("linear acceleration 8.485281 m/s^2"));
  }

  @Test
  void speedAndAccelViolationsAreCollectedTogetherInsteadOfStoppingAtTheFirst() {
    List<TrajectorySample> path =
        List.of(
            sample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0), sample(0.1, 0.0, 0.0, 0.0, 5.0, 0.0, 0.0));

    ValidationReport report = YaplPathConstraintValidator.validate(path, ENVELOPE);

    assertEquals(2, report.violations().size(), report.violations()::toString);
    assertTrue(report.violations().get(0).contains("linear speed"));
    assertTrue(report.violations().get(1).contains("linear acceleration 50.000000"));
  }

  // ---------------------------------------------------------------- field bounds

  @ParameterizedTest(name = "({0}, {1}) is outside the CENTER_RED field")
  @MethodSource("outsideCenterRedPoints")
  void poseOutsideTheCenterRedFieldIsReportedWithTheFieldLimits(double x, double y) {
    ValidationReport report =
        YaplPathConstraintValidator.validate(
            List.of(sample(0.0, x, y, 0.0, 0.0, 0.0, 0.0)), ENVELOPE);

    assertFalse(report.valid());
    assertEquals(1, report.violations().size(), report.violations()::toString);
    String message = report.violations().get(0);
    assertTrue(message.contains("outside the field"), message);
    assertTrue(message.contains("x from -8.270500 to 8.270500 m"), message);
    assertTrue(message.contains("y from -4.034500 to 4.034500 m"), message);
    assertTrue(message.contains("CENTER_RED"), message);
  }

  static Stream<Arguments> outsideCenterRedPoints() {
    double halfL = FIELD_L / 2.0;
    double halfW = FIELD_W / 2.0;
    return Stream.of(
        Arguments.of(halfL + 0.01, 0.0),
        Arguments.of(-halfL - 0.01, 0.0),
        Arguments.of(0.0, halfW + 0.01),
        Arguments.of(0.0, -halfW - 0.01),
        Arguments.of(10.0, 2.0),
        Arguments.of(1e6, -1e6));
  }

  @Test
  void onlyTheSamplesThatLeaveTheFieldAreReported() {
    List<TrajectorySample> path = new ArrayList<>();
    // 1 m/s along +X from x = 7.9: samples 0-18 are inside (x <= 8.2705), 19 and up are outside.
    for (int i = 0; i < 25; i++) {
      double t = i * DT;
      path.add(sample(t, 7.9 + t, 0.0, 0.0, 1.0, 0.0, 0.0));
    }

    ValidationReport report = YaplPathConstraintValidator.validate(path, ENVELOPE);

    assertEquals(6, report.violations().size(), report.violations()::toString);
    assertTrue(report.violations().get(0).startsWith("sample 19 "));
    assertTrue(report.violations().get(5).startsWith("sample 24 "));
  }

  @Test
  void fieldBoundsFollowTheBlueWallCoordinateSystem() {
    ConstraintEnvelope blueWall =
        new ConstraintEnvelope(
            MAX_SPEED, MAX_ACCEL, FIELD_L, FIELD_W, FieldCoordinateSystem.BLUE_WALL);
    TrajectorySample insideBlueOnly = sample(0.0, 10.0, 2.0, 0.0, 0.0, 0.0, 0.0);
    TrajectorySample insideCenterOnly = sample(0.0, -1.0, -1.0, 0.0, 0.0, 0.0, 0.0);

    assertTrue(YaplPathConstraintValidator.validate(List.of(insideBlueOnly), blueWall).valid());
    assertFalse(YaplPathConstraintValidator.validate(List.of(insideBlueOnly), ENVELOPE).valid());
    ValidationReport report =
        YaplPathConstraintValidator.validate(List.of(insideCenterOnly), blueWall);
    assertFalse(report.valid());
    assertTrue(report.violations().get(0).contains("x from 0.000000 to 16.541000 m"));
    assertTrue(report.violations().get(0).contains("BLUE_WALL"));
    assertTrue(YaplPathConstraintValidator.validate(List.of(insideCenterOnly), ENVELOPE).valid());
  }

  // ---------------------------------------------------------------- envelope and report

  @ParameterizedTest(name = "limit {0} is refused")
  @ValueSource(doubles = {0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY})
  void envelopeRejectsNonPositiveOrNonFiniteLimits(double bad) {
    var system = FieldCoordinateSystem.CENTER_RED;
    assertThrows(
        IllegalArgumentException.class,
        () -> new ConstraintEnvelope(bad, MAX_ACCEL, FIELD_L, FIELD_W, system));
    assertThrows(
        IllegalArgumentException.class,
        () -> new ConstraintEnvelope(MAX_SPEED, bad, FIELD_L, FIELD_W, system));
    assertThrows(
        IllegalArgumentException.class,
        () -> new ConstraintEnvelope(MAX_SPEED, MAX_ACCEL, bad, FIELD_W, system));
    assertThrows(
        IllegalArgumentException.class,
        () -> new ConstraintEnvelope(MAX_SPEED, MAX_ACCEL, FIELD_L, bad, system));
  }

  @Test
  void envelopeRejectsMissingCoordinateSystem() {
    assertThrows(
        NullPointerException.class,
        () -> new ConstraintEnvelope(MAX_SPEED, MAX_ACCEL, FIELD_L, FIELD_W, null));
  }

  @Test
  void envelopeBuiltFromMotionConstraintsAndFlipperCopiesLimitsAndField() {
    MotionConstraints constraints = MotionConstraints.defaultSwerve();
    AllianceFlipper flipper =
        new AllianceFlipper(16.0, 8.0, FlipMode.MIRROR_X, FieldCoordinateSystem.BLUE_WALL);

    ConstraintEnvelope envelope = ConstraintEnvelope.of(constraints, flipper);

    assertEquals(constraints.maxLinearMps(), envelope.maxLinearSpeedMps(), 0.0);
    assertEquals(constraints.maxLinearAccelMps2(), envelope.maxLinearAccelMps2(), 0.0);
    assertEquals(16.0, envelope.fieldLengthMeters(), 0.0);
    assertEquals(8.0, envelope.fieldWidthMeters(), 0.0);
    assertEquals(FieldCoordinateSystem.BLUE_WALL, envelope.coordinateSystem());
    assertEquals(0.0, envelope.minXMeters(), 0.0);
    assertEquals(16.0, envelope.maxXMeters(), 0.0);
  }

  @Test
  void defaultFieldEnvelopeMatchesTheWeldedFieldCenteredOnTheOrigin() {
    assertEquals(-FIELD_L / 2.0, ENVELOPE.minXMeters(), 1e-12);
    assertEquals(FIELD_L / 2.0, ENVELOPE.maxXMeters(), 1e-12);
    assertEquals(-FIELD_W / 2.0, ENVELOPE.minYMeters(), 1e-12);
    assertEquals(FIELD_W / 2.0, ENVELOPE.maxYMeters(), 1e-12);
    assertEquals(FieldCoordinateSystem.CENTER_RED, ENVELOPE.coordinateSystem());
  }

  @Test
  void reportRefusesAValidFlagThatDisagreesWithItsViolations() {
    assertThrows(IllegalArgumentException.class, () -> new ValidationReport(true, List.of("bad")));
    assertThrows(IllegalArgumentException.class, () -> new ValidationReport(false, List.of()));
  }

  @Test
  void reportViolationListIsAnUnmodifiableCopy() {
    List<String> messages = new ArrayList<>(List.of("first"));
    ValidationReport report = ValidationReport.of(messages);
    messages.add("second");

    assertEquals(List.of("first"), report.violations());
    assertThrows(UnsupportedOperationException.class, () -> report.violations().add("third"));
  }

  // ---------------------------------------------------------------- helpers

  /**
   * Straight drive from (-5, 1) along +X: 2 m/s^2 up to 3 m/s over 1.5 s, cruise 1 s, brake 1.5 s,
   * while the heading turns at 0.5 rad/s. Positions are exact integrals of the velocity.
   */
  private static List<TrajectorySample> trapezoidPath() {
    double accel = 2.0;
    double cruise = 3.0;
    double rampTime = cruise / accel;
    double cruiseTime = 1.0;
    double total = 2.0 * rampTime + cruiseTime;
    double rampDistance = 0.5 * accel * rampTime * rampTime;
    List<TrajectorySample> samples = new ArrayList<>();
    int steps = (int) Math.round(total / DT);
    for (int i = 0; i <= steps; i++) {
      double t = i * DT;
      double v;
      double s;
      if (t < rampTime) {
        v = accel * t;
        s = 0.5 * accel * t * t;
      } else if (t < rampTime + cruiseTime) {
        v = cruise;
        s = rampDistance + cruise * (t - rampTime);
      } else {
        double tb = t - rampTime - cruiseTime;
        v = Math.max(0.0, cruise - accel * tb);
        s = rampDistance + cruise * cruiseTime + cruise * tb - 0.5 * accel * tb * tb;
      }
      samples.add(sample(t, -5.0 + s, 1.0, 0.5 * t, v, 0.0, 0.5));
    }
    return samples;
  }

  private static TrajectorySample sample(
      double t, double x, double y, double headingRad, double vx, double vy, double omega) {
    return new TrajectorySample(
        t, new Pose2d(x, y, new Rotation2d(headingRad)), new ChassisVelocities(vx, vy, omega));
  }

  private static TrajectorySample withField(TrajectorySample s, String field, double value) {
    double[] v = {
      s.pose().getX(),
      s.pose().getY(),
      s.pose().getRotation().getRadians(),
      s.fieldVelocities().vx,
      s.fieldVelocities().vy,
      s.fieldVelocities().omega
    };
    int slot = Arrays.asList("x", "y", "heading", "vx", "vy", "omega").indexOf(field);
    if (slot < 0) {
      throw new IllegalArgumentException("unknown field " + field);
    }
    v[slot] = value;
    return sample(s.timestampSeconds(), v[0], v[1], v[2], v[3], v[4], v[5]);
  }
}
