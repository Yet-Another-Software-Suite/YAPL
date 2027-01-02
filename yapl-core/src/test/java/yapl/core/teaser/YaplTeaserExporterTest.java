// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.teaser;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.teaser.YaplTeaserExporter.Event;
import yapl.core.teaser.YaplTeaserExporter.Metrics;
import yapl.core.teaser.YaplTeaserExporter.PlannedPoint;
import yapl.core.trajectory.TrajectorySample;

class YaplTeaserExporterTest {
  private static final String NUMBER = "(-?\\d+\\.\\d+(?:E-?\\d+)?)";
  private static final Pattern TELEMETRY_LINE =
      Pattern.compile(
          "\\{\"frame\":(\\d+),\"t\":"
              + NUMBER
              + ",\"event\":(?:null|\"(corner_brake|goal_brake)\"),\"metrics\":\\{\"speedMps\":"
              + NUMBER
              + ",\"crossTrackErrorM\":"
              + NUMBER
              + ",\"headingErrorRad\":"
              + NUMBER
              + ",\"lookaheadX\":"
              + NUMBER
              + ",\"lookaheadY\":"
              + NUMBER
              + "}}");
  private static final Pattern PLANNED_LINE =
      Pattern.compile(
          "\\{\"t\":"
              + NUMBER
              + ",\"x\":"
              + NUMBER
              + ",\"y\":"
              + NUMBER
              + ",\"headingRad\":"
              + NUMBER
              + ",\"vx\":"
              + NUMBER
              + ",\"vy\":"
              + NUMBER
              + ",\"omega\":"
              + NUMBER
              + ",\"brakingZone\":(true|false)},?");

  private static final Metrics METRICS = new Metrics(1.0, 0.0, 0.0, 0.0, 0.0);
  private static final double[] ORIGIN = {0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0};

  @TempDir static Path captures;
  private static Path scene;
  private static ByteBuffer states;
  private static List<Frame> frames;

  private record Frame(double t, String event, double speed, double crossTrack, double heading) {}

  private record Planned(double t, double x, double y, double speed, boolean brakingZone) {}

  @BeforeAll
  static void captureScene() throws IOException {
    scene = PathingBrakingScenario.capture(captures);
    states = readStates(scene);
    frames = new ArrayList<>();
    for (String line : Files.readAllLines(scene.resolve(YaplTeaserExporter.TELEMETRY_FILE))) {
      Matcher match = TELEMETRY_LINE.matcher(line);
      assertTrue(match.matches(), line);
      assertEquals(frames.size(), Integer.parseInt(match.group(1)));
      frames.add(
          new Frame(
              Double.parseDouble(match.group(2)),
              match.group(3),
              Double.parseDouble(match.group(4)),
              Double.parseDouble(match.group(5)),
              Double.parseDouble(match.group(6))));
    }
  }

  @Test
  void statesHeaderAndFileSizeMatchTheYapsFormat() {
    byte[] magic = new byte[4];
    states.get(0, magic);
    assertArrayEquals("YAPS".getBytes(StandardCharsets.US_ASCII), magic);
    assertEquals(1, states.getInt(4));
    assertEquals(7, states.getInt(8));
    assertEquals(6, states.getInt(12));
    assertEquals(60.0, states.getDouble(20));
    assertEquals(0, states.getInt(28));

    int frameCount = states.getInt(16);
    assertTrue(frameCount > 0);
    assertEquals(frames.size(), frameCount);
    assertEquals(32 + frameCount * 64, states.capacity());
  }

  @Test
  void timestampsGrowByOneFrameInBothFiles() {
    for (int i = 0; i < frames.size(); i++) {
      double t = states.getDouble(32 + i * 64);
      assertEquals(i / 60.0, t);
      assertEquals(t, frames.get(i).t());
      assertTrue(i == 0 || t > frames.get(i - 1).t());
    }
  }

  @Test
  void rootPosesAreContinuousUnitQuaternionsOnTheFloor() {
    for (int i = 0; i < frames.size(); i++) {
      int at = 32 + i * 64;
      double qw = states.getDouble(at + 32);
      double qz = states.getDouble(at + 56);
      assertEquals(1.0, Math.hypot(qw, qz), 1e-12);
      assertEquals(0.0, states.getDouble(at + 24));
      assertEquals(0.0, states.getDouble(at + 40));
      assertEquals(0.0, states.getDouble(at + 48));
      if (i > 0) {
        // 4.03 m/s is the top speed of the run, and a flipped sign would be a step of up to 2.
        double step =
            Math.hypot(
                states.getDouble(at + 8) - states.getDouble(at - 56),
                states.getDouble(at + 16) - states.getDouble(at - 48));
        assertTrue(step < 4.5 / 60.0, "frame " + i + " jumps by " + step + " m");
        assertEquals(states.getDouble(at - 32), qw, 0.05);
        assertEquals(states.getDouble(at - 8), qz, 0.05);
      }
    }
  }

  @Test
  void plannedPathCoversTheRouteAndMarksFiveBrakingZones() throws IOException {
    List<Planned> plan = readPlan();
    assertFalse(plan.isEmpty());

    int zones = 0;
    for (int i = 1; i < plan.size(); i++) {
      assertTrue(plan.get(i).t() > plan.get(i - 1).t());
      if (plan.get(i).speed() < plan.get(i - 1).speed() - 1e-6) {
        assertTrue(plan.get(i).brakingZone(), "sample " + i + " slows down");
      }
      if (plan.get(i).brakingZone() && !plan.get(i - 1).brakingZone()) {
        zones++;
      }
    }
    assertEquals(5, zones);

    List<Pose2d> waypoints = PathingBrakingScenario.path().waypoints();
    Planned first = plan.get(0);
    Planned last = plan.get(plan.size() - 1);
    assertEquals(waypoints.get(0).getX(), first.x(), 1e-9);
    assertEquals(waypoints.get(0).getY(), first.y(), 1e-9);
    assertEquals(waypoints.get(5).getX(), last.x(), 1e-9);
    assertEquals(waypoints.get(5).getY(), last.y(), 1e-9);
    assertTrue(last.brakingZone());
  }

  @Test
  void robotBrakesAfterEveryMarkerAndForTheGoalLast() {
    List<String> events = frames.stream().map(Frame::event).filter(Objects::nonNull).toList();
    assertEquals(
        List.of("corner_brake", "corner_brake", "corner_brake", "corner_brake", "goal_brake"),
        events);
    for (int i = 0; i < frames.size(); i++) {
      if (frames.get(i).event() != null) {
        double before = frames.get(i).speed();
        double after = frames.get(i + 45).speed();
        assertTrue(before > 3.0, "marker at frame " + i + " at only " + before + " m/s");
        assertTrue(after < 0.5 * before, "no braking after frame " + i + ": " + after + " m/s");
      }
    }
  }

  @Test
  void robotStaysNearThePathAndStopsAtTheGoal() {
    for (Frame frame : frames) {
      assertTrue(frame.crossTrack() >= 0.0 && frame.crossTrack() < 0.20, frame.toString());
      assertTrue(Math.abs(frame.heading()) < Math.toRadians(5.0), frame.toString());
    }
    int last = 32 + (frames.size() - 1) * 64;
    Pose2d goal = PathingBrakingScenario.path().waypoints().get(5);
    assertEquals(goal.getX(), states.getDouble(last + 8), 0.04);
    assertEquals(goal.getY(), states.getDouble(last + 16), 0.04);
    assertEquals(0.0, frames.get(frames.size() - 1).speed(), 0.01);
  }

  @Test
  void secondRunWritesTheSameBytes(@TempDir Path other) throws IOException {
    Path again = PathingBrakingScenario.capture(other);
    for (String file :
        List.of(
            YaplTeaserExporter.STATES_FILE,
            YaplTeaserExporter.PLANNED_PATH_FILE,
            YaplTeaserExporter.TELEMETRY_FILE)) {
      assertEquals(-1L, Files.mismatch(scene.resolve(file), again.resolve(file)), file);
    }
  }

  @Test
  void frameCountIsWrittenOnClose(@TempDir Path directory) throws IOException {
    YaplTeaserExporter exporter = new YaplTeaserExporter(directory, onePoint());
    exporter.writeFrame(0.0, ORIGIN, null, METRICS);
    exporter.writeFrame(0.5, ORIGIN, Event.GOAL_BRAKE, METRICS);
    exporter.close();
    exporter.close();

    assertEquals(2, exporter.frameCount());
    assertEquals(2, readStates(directory).getInt(16));
    assertThrows(
        IllegalStateException.class, () -> exporter.writeFrame(1.0, ORIGIN, null, METRICS));
  }

  @Test
  void badFramesAreRefusedAndLeaveNoTrace(@TempDir Path directory) throws IOException {
    try (YaplTeaserExporter exporter = new YaplTeaserExporter(directory, onePoint())) {
      exporter.writeFrame(0.0, ORIGIN, null, METRICS);
      assertRefused(exporter, 0.0, ORIGIN);
      assertRefused(exporter, Double.NaN, ORIGIN);
      assertRefused(exporter, 1.0, new double[6]);
      assertRefused(exporter, 1.0, new double[7]);
      assertRefused(exporter, 1.0, new double[] {Double.NaN, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0});
    }
    assertThrows(IllegalArgumentException.class, () -> new Metrics(Double.NaN, 0.0, 0.0, 0.0, 0.0));
    assertThrows(
        IllegalArgumentException.class, () -> new YaplTeaserExporter(directory, List.of()));

    assertEquals(32 + 64, readStates(directory).capacity());
    List<String> lines = Files.readAllLines(directory.resolve(YaplTeaserExporter.TELEMETRY_FILE));
    assertEquals(1, lines.size());
    Matcher match = TELEMETRY_LINE.matcher(lines.get(0));
    assertTrue(match.matches());
    assertNull(match.group(3));
  }

  private static void assertRefused(YaplTeaserExporter exporter, double t, double[] rootPose) {
    assertThrows(
        IllegalArgumentException.class, () -> exporter.writeFrame(t, rootPose, null, METRICS));
  }

  private static List<PlannedPoint> onePoint() {
    return List.of(
        new PlannedPoint(
            new TrajectorySample(
                0.0, new Pose2d(0.0, 0.0, new Rotation2d()), new ChassisVelocities(0.0, 0.0, 0.0)),
            false));
  }

  private static ByteBuffer readStates(Path directory) throws IOException {
    return ByteBuffer.wrap(Files.readAllBytes(directory.resolve(YaplTeaserExporter.STATES_FILE)))
        .order(ByteOrder.LITTLE_ENDIAN);
  }

  private static List<Planned> readPlan() throws IOException {
    List<String> lines = Files.readAllLines(scene.resolve(YaplTeaserExporter.PLANNED_PATH_FILE));
    assertEquals("[", lines.get(0));
    assertEquals("]", lines.get(lines.size() - 1));
    List<Planned> plan = new ArrayList<>();
    for (String line : lines.subList(1, lines.size() - 1)) {
      Matcher match = PLANNED_LINE.matcher(line);
      assertTrue(match.matches(), line);
      plan.add(
          new Planned(
              Double.parseDouble(match.group(1)),
              Double.parseDouble(match.group(2)),
              Double.parseDouble(match.group(3)),
              Math.hypot(Double.parseDouble(match.group(5)), Double.parseDouble(match.group(6))),
              Boolean.parseBoolean(match.group(8))));
    }
    return plan;
  }
}
