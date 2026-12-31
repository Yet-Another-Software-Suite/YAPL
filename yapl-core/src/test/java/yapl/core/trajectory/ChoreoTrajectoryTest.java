// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.EnumSource;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.HolonomicSample;
import yapl.core.AllianceFlipper;
import yapl.core.AllianceFlipper.FlipMode;
import yapl.core.FieldCoordinateSystem;
import yapl.core.events.EventTracker;
import yapl.core.events.PathEvent;

/**
 * Reads {@code choreo-v3-two-legs.traj}. In the file's Blue corner frame the robot starts at rest at
 * (2, 1.5, 3 rad), accelerates with (2, 0.6, 0.8) for 1 s, then brakes with the opposite for 1 s.
 * The heading passes 180 degrees on the way. Choreo rounds to 5 decimals.
 */
class ChoreoTrajectoryTest {
  private static final double FIELD_L = 16.541;
  private static final double FIELD_W = 8.069;
  private static final double EXACT = 1e-9;
  private static final double ROUNDED = 2e-5;

  private static String fixture;
  private static ChoreoTrajectory choreo;

  @BeforeAll
  static void readFixture() throws IOException {
    try (var in = ChoreoTrajectoryTest.class.getResourceAsStream("choreo-v3-two-legs.traj")) {
      fixture = new String(in.readAllBytes(), StandardCharsets.UTF_8);
    }
    choreo = ChoreoTrajectory.parse(fixture);
  }

  @Test
  void samplesConvertedBackToTheBlueCornerMatchTheFile() {
    Map<?, ?> output = (Map<?, ?>) ((Map<?, ?>) PathJsonParser.parse(fixture)).get("trajectory");
    List<?> raw = (List<?>) output.get("samples");
    List<HolonomicSample> samples = choreo.trajectory().getSamples();
    assertEquals(41, samples.size());
    assertEquals(raw.size(), samples.size());
    for (int i = 0; i < raw.size(); i++) {
      Map<?, ?> expected = (Map<?, ?>) raw.get(i);
      HolonomicSample s = samples.get(i);
      assertEquals(value(expected, "t"), s.time, 0.0);
      assertPose(
          value(expected, "x"),
          value(expected, "y"),
          value(expected, "heading"),
          FieldCoordinateSystem.centerRedToBlueWall(s.pose, FIELD_L, FIELD_W),
          EXACT);
      ChassisVelocities v = FieldCoordinateSystem.rotateFieldVelocities180(s.velocity);
      assertEquals(value(expected, "vx"), v.vx, EXACT);
      assertEquals(value(expected, "vy"), v.vy, EXACT);
      assertEquals(value(expected, "omega"), v.omega, EXACT);
      assertEquals(value(expected, "ax"), -s.acceleration.ax, EXACT);
      assertEquals(value(expected, "ay"), -s.acceleration.ay, EXACT);
      assertEquals(value(expected, "alpha"), s.acceleration.alpha, EXACT);
    }
  }

  /** The origins come from WPILib itself, so this does not depend on YAPL's own conversion. */
  @Test
  void samplesAreInWpilibFieldCenterFrame() {
    Field field = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
    field.setOrigin(Field.OriginPosition.FIELD_CENTER);
    assertEquals(0.0, field.getOrigin().toPose2d().getTranslation().getNorm(), 0.0);
    field.setOrigin(Field.OriginPosition.BLUE_ALLIANCE_WALL_RIGHT_SIDE);
    Pose2d blueOrigin = field.getOrigin().toPose2d();

    for (HolonomicSample s : choreo.trajectory().getSamples()) {
      Motion blue = Motion.at(s.time);
      Pose2d expected =
          blueOrigin.transformBy(new Transform2d(blue.x, blue.y, new Rotation2d(blue.heading)));
      assertPose(
          expected.getX(), expected.getY(), expected.getRotation().getRadians(), s.pose, ROUNDED);
      ChassisVelocities velocity =
          new ChassisVelocities(blue.vx, blue.vy, blue.omega)
              .toFieldRelative(blueOrigin.getRotation());
      assertVelocities(velocity.vx, velocity.vy, velocity.omega, s.velocity, ROUNDED);
    }
  }

  @Test
  void driveAwayFromTheBlueWallHasLiteralCenterRedValues() {
    HolonomicSample start = choreo.trajectory().start();
    assertPose(6.2705, 2.5345, 3.0 - Math.PI, start.pose, EXACT);

    // Away from the Blue wall is -X. The robot turns counter-clockwise in both frames.
    HolonomicSample fastest = choreo.trajectory().sampleAt(1.0);
    assertPose(5.2705, 2.2345, 3.4 - Math.PI, fastest.pose, EXACT);
    assertVelocities(-2.0, -0.6, 0.8, fastest.velocity, EXACT);
    assertEquals(2.0, choreo.trajectory().duration(), EXACT);
  }

  @Test
  void samplingBetweenPointsFollowsTheMotion() {
    for (double t = 0.0; t <= 2.0; t += 0.007) {
      Motion blue = Motion.at(t);
      HolonomicSample s = choreo.trajectory().sampleAt(t);
      assertPose(
          blue.x,
          blue.y,
          blue.heading,
          FieldCoordinateSystem.centerRedToBlueWall(s.pose, FIELD_L, FIELD_W),
          ROUNDED);
      assertVelocities(-blue.vx, -blue.vy, blue.omega, s.velocity, ROUNDED);
    }
  }

  @ParameterizedTest
  @CsvSource({
    // mode, then x, y, heading, vx, vy, omega on the other alliance at t = 1 s
    "ROTATIONAL_180, -5.2705, -2.2345, 3.4,               2.0,  0.6,  0.8",
    "MIRROR_X,       -5.2705,  2.2345, -3.4,              2.0, -0.6, -0.8",
    "MIRROR_Y,        5.2705, -2.2345, -0.25840734641021, -2.0,  0.6, -0.8",
    "NONE,            5.2705,  2.2345, 0.25840734641021, -2.0, -0.6,  0.8",
  })
  void flipMatchesHandComputedValues(
      FlipMode mode, double x, double y, double heading, double vx, double vy, double omega) {
    AllianceFlipper flipper = new AllianceFlipper(FIELD_L, FIELD_W, mode);
    HolonomicSample red = choreo.flip(flipper).trajectory().sampleAt(1.0);
    assertPose(x, y, heading, red.pose, EXACT);
    assertVelocities(vx, vy, omega, red.velocity, EXACT);

    TrajectorySample autoPathRed = choreo.toAutoPath(flipper).sampleAt(1.0, true).orElseThrow();
    assertPose(x, y, heading, autoPathRed.pose(), EXACT);
    assertVelocities(vx, vy, omega, autoPathRed.fieldVelocities(), EXACT);
  }

  @ParameterizedTest
  @EnumSource(FlipMode.class)
  void flippingTwiceGivesTheOriginalAndKeepsEvents(FlipMode mode) {
    AllianceFlipper flipper = new AllianceFlipper(FIELD_L, FIELD_W, mode);
    ChoreoTrajectory once = choreo.flip(flipper);
    ChoreoTrajectory twice = once.flip(flipper);
    assertEquals(choreo.events(), once.events());
    for (int i = 0; i < choreo.trajectory().getSamples().size(); i++) {
      HolonomicSample expected = choreo.trajectory().getSamples().get(i);
      HolonomicSample actual = twice.trajectory().getSamples().get(i);
      assertPose(
          expected.pose.getX(),
          expected.pose.getY(),
          expected.pose.getRotation().getRadians(),
          actual.pose,
          EXACT);
      ChassisVelocities v = expected.velocity;
      assertVelocities(v.vx, v.vy, v.omega, actual.velocity, EXACT);
      ChassisAccelerations a = expected.acceleration;
      assertEquals(a.ax, actual.acceleration.ax, EXACT);
      assertEquals(a.ay, actual.acceleration.ay, EXACT);
      assertEquals(a.alpha, actual.acceleration.alpha, EXACT);
    }
  }

  /** A flipped trajectory only samples correctly if its accelerations are flipped as well. */
  @ParameterizedTest
  @EnumSource(FlipMode.class)
  void flippingAndSamplingCanBeSwapped(FlipMode mode) {
    AllianceFlipper flipper = new AllianceFlipper(FIELD_L, FIELD_W, mode);
    ChoreoTrajectory flipped = choreo.flip(flipper);
    for (double t = 0.0; t <= 2.0; t += 0.013) {
      Pose2d expected = flipper.flip(choreo.trajectory().sampleAt(t).pose);
      HolonomicSample actual = flipped.trajectory().sampleAt(t);
      assertPose(
          expected.getX(),
          expected.getY(),
          expected.getRotation().getRadians(),
          actual.pose,
          EXACT);
    }
  }

  @Test
  void eventsHaveTheWaypointTimePlusTheOffset() {
    assertEquals(
        List.of(
            PathEvent.atTime(0.25, "deployIntake"),
            PathEvent.atTime(0.9, "spinUp"),
            PathEvent.atTime(2.0, "score")),
        choreo.events());
    assertEquals(List.of("noWaypoint", "beforeStart"), choreo.skippedEvents());
  }

  @Test
  void eventTrackerFiresEachMarkerOnceAtItsTime() {
    EventTracker tracker = new EventTracker(choreo.events());
    List<String> log = new ArrayList<>();
    for (int tick = 0; tick <= 100; tick++) {
      double t = tick * 0.02;
      tracker.update(t / 2.0, 0.0, t, choreo.trajectory().sampleAt(t).pose, n -> log.add(n + t));
    }
    assertEquals(List.of("deployIntake0.26", "spinUp0.9", "score2.0"), log);
  }

  @Test
  void pathImporterReadsTheSameSamplesAndEventTimes() {
    AutoPath imported = PathImporter.importPathJson(fixture, "fallback");
    AutoPath direct =
        choreo.toAutoPath(new AllianceFlipper(FIELD_L, FIELD_W, FlipMode.ROTATIONAL_180));
    assertEquals(choreo.events(), imported.events());
    assertEquals(choreo.events(), direct.events());
    assertEquals(imported.name(), direct.name());
    for (boolean red : new boolean[] {false, true}) {
      for (double t = 0.0; t <= 2.0; t += 0.05) {
        TrajectorySample a = imported.sampleAt(t, red).orElseThrow();
        TrajectorySample b = direct.sampleAt(t, red).orElseThrow();
        assertPose(
            a.pose().getX(), a.pose().getY(), a.pose().getRotation().getRadians(), b.pose(), EXACT);
        ChassisVelocities v = a.fieldVelocities();
        assertVelocities(v.vx, v.vy, v.omega, b.fieldVelocities(), EXACT);
      }
    }
  }

  @Test
  void waypointsAndSplitsAreRead() {
    assertEquals("twoLegs", choreo.name());
    assertEquals(List.of(0.0, 1.0, 2.0), choreo.waypointTimesSeconds());
    assertEquals(List.of(0, 20), choreo.splits());
    assertEquals(
        List.of(0, 20),
        ChoreoTrajectory.parse(replace("\"splits\":[0,20]", "\"splits\":[20]")).splits());
    AutoPath path =
        choreo.toAutoPath(new AllianceFlipper(FIELD_L, FIELD_W, FlipMode.ROTATIONAL_180));
    assertEquals(3, path.waypoints().size());
    assertPose(5.2705, 2.2345, 3.4 - Math.PI, path.waypoints().get(1), EXACT);
  }

  @Test
  void centerRedFileIsNotConverted(@TempDir Path dir) throws IOException {
    String marked =
        replace("\"version\":3", "\"version\":3,\"fieldCoordinateSystem\":\"CENTER_RED\"");
    Path file = dir.resolve("twoLegs.traj");
    Files.writeString(file, fixture);
    for (ChoreoTrajectory t :
        List.of(
            ChoreoTrajectory.parse(marked),
            ChoreoTrajectory.load(file, FieldCoordinateSystem.CENTER_RED))) {
      HolonomicSample s = t.trajectory().sampleAt(1.0);
      assertPose(3.0, 1.8, 3.4, s.pose, EXACT);
      assertVelocities(2.0, 0.6, 0.8, s.velocity, EXACT);
    }
    assertPose(6.2705, 2.5345, 3.0 - Math.PI, startOf(ChoreoTrajectory.load(file)), EXACT);
    assertRejected(
        "marked CENTER_RED", () -> ChoreoTrajectory.parse(marked, FieldCoordinateSystem.BLUE_WALL));
  }

  @Test
  void unusableFilesAreRejectedWithTheReason() {
    assertRejected("schema version 4", () -> parseWith("\"version\":3", "\"version\":4"));
    assertRejected("Missing number version", () -> parseWith("\"version\":3", "\"v\":3"));
    assertRejected("Differential", () -> parseWith("\"Swerve\"", "\"Differential\""));
    assertRejected(
        "Generate it", () -> parseWith("\"sampleType\":\"Swerve\"", "\"sampleType\":null"));
    assertRejected("samples[1].t", () -> parseWith("\"t\":0.05,", "\"t\":-1,"));
    assertRejected("never decrease", () -> parseWith("\"t\":0.1,", "\"t\":0.01,"));
    assertRejected("alpha in samples[0]", () -> parseWith("\"alpha\":0.8", "\"beta\":0.8"));
    assertRejected("splits: 41.0", () -> parseWith("[0,20]", "[0,41]"));
    assertRejected(
        "offset", () -> parseWith("\"offset\":{\"exp\":\"0.25 s\", \"val\":0.25}", "\"o\":1"));
    assertRejected("JSON object", () -> ChoreoTrajectory.parse("[]"));
  }

  @Test
  void blueWallFlipperIsRejected() {
    AllianceFlipper legacy =
        new AllianceFlipper(
            FIELD_L, FIELD_W, FlipMode.ROTATIONAL_180, FieldCoordinateSystem.BLUE_WALL);
    assertRejected("CENTER_RED", () -> choreo.flip(legacy));
    assertRejected("CENTER_RED", () -> choreo.toAutoPath(legacy));
  }

  /** The motion in the fixture, computed without reading it. */
  private record Motion(double x, double y, double heading, double vx, double vy, double omega) {
    static Motion at(double t) {
      double speed = t <= 1.0 ? t : 2.0 - t;
      double distance = t <= 1.0 ? 0.5 * t * t : 1.0 - 0.5 * (2.0 - t) * (2.0 - t);
      return new Motion(
          2.0 + 2.0 * distance,
          1.5 + 0.6 * distance,
          3.0 + 0.8 * distance,
          2.0 * speed,
          0.6 * speed,
          0.8 * speed);
    }
  }

  private static Pose2d startOf(ChoreoTrajectory t) {
    return t.trajectory().start().pose;
  }

  private static ChoreoTrajectory parseWith(String... replacements) {
    return ChoreoTrajectory.parse(replace(replacements));
  }

  /** Replaces the first match of every pair, and fails if the fixture has no such text. */
  private static String replace(String... replacements) {
    String json = fixture;
    for (int i = 0; i < replacements.length; i += 2) {
      int at = json.indexOf(replacements[i]);
      assertTrue(at >= 0, "Not in the fixture: " + replacements[i]);
      json =
          json.substring(0, at)
              + replacements[i + 1]
              + json.substring(at + replacements[i].length());
    }
    return json;
  }

  private static void assertRejected(
      String reason, org.junit.jupiter.api.function.Executable action) {
    String message = assertThrows(IllegalArgumentException.class, action).getMessage();
    assertTrue(message.contains(reason), message);
  }

  private static double value(Map<?, ?> object, String key) {
    return ((Number) object.get(key)).doubleValue();
  }

  /** Compares headings by their difference, so that -180 and 180 degrees count as equal. */
  private static void assertPose(
      double x, double y, double headingRad, Pose2d actual, double tolerance) {
    assertEquals(x, actual.getX(), tolerance);
    assertEquals(y, actual.getY(), tolerance);
    assertEquals(
        0.0, actual.getRotation().minus(new Rotation2d(headingRad)).getRadians(), tolerance);
  }

  private static void assertVelocities(
      double vx, double vy, double omega, ChassisVelocities actual, double tolerance) {
    assertEquals(vx, actual.vx, tolerance);
    assertEquals(vy, actual.vy, tolerance);
    assertEquals(omega, actual.omega, tolerance);
  }
}
