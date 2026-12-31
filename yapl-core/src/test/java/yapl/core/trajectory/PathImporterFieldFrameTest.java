// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.AllianceFlipper;
import yapl.core.FieldCoordinateSystem;
import yapl.core.events.EventTracker;
import yapl.core.events.PathEvent;

class PathImporterFieldFrameTest {
  private static final double FIELD_L = 16.541;
  private static final double FIELD_W = 8.069;

  /** Drives from the Blue side toward the Red wall, drifting to the driver's left. */
  private static final String SAMPLES =
      """
      "samples": [
        { "t": 0.0, "x": 2.0, "y": 1.5, "heading": 0.5, "vx": 2.0, "vy": 0.5, "omega": 0.3 },
        { "t": 1.0, "x": 4.0, "y": 2.0, "heading": 0.8, "vx": 2.0, "vy": 0.5, "omega": 0.3 }
      ],
      "events": [
        { "name": "zone", "triggerType": "POSE_RADIUS", "x": 3.0, "y": 1.75, "radius": 0.4 },
        { "name": "half", "triggerType": "PROGRESS_RATIO", "value": 0.5 }
      ]
      """;

  private static String file(String marker) {
    return marker == null
        ? "{" + SAMPLES + "}"
        : "{\"fieldCoordinateSystem\": \"" + marker + "\"," + SAMPLES + "}";
  }

  @Test
  void fileWithoutMarkerKeepsItsPhysicalPlaceAndDirection() {
    AutoPath path = PathImporter.importPathJson(file(null), "legacy");

    TrajectorySample start = path.sampleAt(0.0, false).orElseThrow();
    assertPose(6.2705, 2.5345, 0.5 + Math.PI, start.pose());
    // Away from the Blue wall is -X in CENTER_RED.
    assertVelocities(-2.0, -0.5, 0.3, start.fieldVelocities());

    TrajectorySample middle = path.sampleAt(0.5, false).orElseThrow();
    Pose2d physical = FieldCoordinateSystem.centerRedToBlueWall(middle.pose(), FIELD_L, FIELD_W);
    assertPose(3.0, 1.75, 0.65, physical);

    // The velocity still points from the first sample to the second.
    Pose2d end = path.sampleAt(1.0, false).orElseThrow().pose();
    assertEquals(end.getX() - start.pose().getX(), start.fieldVelocities().vx, 1e-9);
    assertEquals(end.getY() - start.pose().getY(), start.fieldVelocities().vy, 1e-9);
    assertPose(6.2705, 2.5345, 0.5 + Math.PI, path.waypoints().get(0));
  }

  @Test
  void waypointOnlyFileSynthesizesVelocitiesTowardTheConvertedGoal() {
    AutoPath path =
        PathImporter.importPathJson(
            """
            { "globalConstraints": { "maxVelocity": 3.0 },
              "waypoints": [ { "anchor": { "x": 1.5, "y": 3.0 } },
                             { "anchor": { "x": 4.5, "y": 3.0 } } ] }
            """,
            "anchors");

    // 3m from rest to rest at 3m/s^2 takes 2s, and is halfway along at its top speed after 1s.
    TrajectorySample middle = path.sampleAt(1.0, false).orElseThrow();
    assertPose(8.2705 - 3.0, 4.0345 - 3.0, Math.PI, middle.pose());
    assertVelocities(-3.0, 0.0, 0.0, middle.fieldVelocities());
  }

  /** One route, as Studio wrote it before and after it moved to the center origin. */
  @Test
  void studioExportsFromBothOriginsGiveTheSamePath() {
    AutoPath centered =
        PathImporter.importPathJson(
            studioFile("CENTER_RED", 6.0705, 0.0045, 180.0, 2.2705, -1.5155, -90.0), "studio");
    AutoPath older =
        PathImporter.importPathJson(studioFile(null, 2.2, 4.03, 0.0, 6.0, 5.55, 90.0), "studio");

    assertPose(6.0705, 0.0045, Math.PI, centered.waypoints().get(0));
    assertPose(2.2705, -1.5155, -Math.PI / 2.0, centered.waypoints().get(1));
    assertEquals(2.0, centered.cruiseSpeedMps(), 1e-9);
    assertEquals(centered.totalTimeSeconds(), older.totalTimeSeconds(), 1e-9);
    for (double t = 0.0; t < centered.totalTimeSeconds(); t += 0.1) {
      TrajectorySample expected = centered.sampleAt(t, false).orElseThrow();
      TrajectorySample actual = older.sampleAt(t, false).orElseThrow();
      assertPose(
          expected.pose().getX(),
          expected.pose().getY(),
          expected.pose().getRotation().getRadians(),
          actual.pose());
      assertVelocities(
          expected.fieldVelocities().vx,
          expected.fieldVelocities().vy,
          expected.fieldVelocities().omega,
          actual.fieldVelocities());
    }
  }

  private static String studioFile(
      String marker, double x0, double y0, double deg0, double x1, double y1, double deg1) {
    return "{ \"format\": \"yapl-path\", "
        + (marker == null ? "" : "\"fieldCoordinateSystem\": \"" + marker + "\", ")
        + "\"robotConfig\": { \"maxVel\": 2.0, \"maxAccel\": 1.5 }, \"waypoints\": ["
        + studioWaypoint(x0, y0, deg0)
        + ","
        + studioWaypoint(x1, y1, deg1)
        + "] }";
  }

  private static String studioWaypoint(double x, double y, double deg) {
    return "{ \"xMeters\": " + x + ", \"yMeters\": " + y + ", \"headingDeg\": " + deg + " }";
  }

  @Test
  void centerRedFileIsNotConverted() {
    AutoPath stated =
        PathImporter.importPathJson(file(null), "p", 3.5, FieldCoordinateSystem.CENTER_RED);
    AutoPath marked = PathImporter.importPathJson(file("CENTER_RED"), "p");
    AutoPath both =
        PathImporter.importPathJson(file("CENTER_RED"), "p", 3.5, FieldCoordinateSystem.CENTER_RED);

    for (AutoPath path : List.of(stated, marked, both)) {
      TrajectorySample start = path.sampleAt(0.0, false).orElseThrow();
      assertPose(2.0, 1.5, 0.5, start.pose());
      assertVelocities(2.0, 0.5, 0.3, start.fieldVelocities());
      assertPose(3.0, 1.75, 0.0, path.events().get(0).triggerPose());
    }
  }

  @Test
  void blueWallFileIsConvertedWhetherStatedOrMarked(@TempDir Path dir) throws IOException {
    Path legacyFile = dir.resolve("legacy.json");
    Files.writeString(legacyFile, file(null));
    Path centeredFile = dir.resolve("centered.json");
    Files.writeString(centeredFile, file("CENTER_RED"));

    for (AutoPath path :
        List.of(
            PathImporter.importPath(legacyFile),
            PathImporter.importPath(legacyFile, 3.5, FieldCoordinateSystem.BLUE_WALL),
            PathImporter.importPathJson(file("BLUE_WALL"), "p"))) {
      assertPose(6.2705, 2.5345, 0.5 + Math.PI, path.waypoints().get(0));
    }
    assertPose(2.0, 1.5, 0.5, PathImporter.importPath(centeredFile).waypoints().get(0));
  }

  @Test
  void contradictingOrUnknownMarkerIsRejected() {
    assertThrows(
        IllegalArgumentException.class,
        () ->
            PathImporter.importPathJson(
                file("CENTER_RED"), "p", 3.5, FieldCoordinateSystem.BLUE_WALL));
    assertThrows(
        IllegalArgumentException.class, () -> PathImporter.importPathJson(file("center_red"), "p"));
    assertThrows(
        IllegalArgumentException.class,
        () -> PathImporter.importPathJson("{\"fieldCoordinateSystem\": 1," + SAMPLES + "}", "p"));
  }

  @Test
  void poseRadiusEventFiresAtTheSamePhysicalPlace() {
    AutoPath path = PathImporter.importPathJson(file(null), "legacy");
    PathEvent zone = path.events().get(0);
    assertEquals(PathEvent.TriggerType.POSE_RADIUS, zone.triggerType());
    assertEquals(0.4, zone.poseRadiusMeters(), 1e-9);
    assertPose(8.2705 - 3.0, 4.0345 - 1.75, Math.PI, zone.triggerPose());
    assertEquals(PathEvent.atProgress(0.5, "half"), path.events().get(1));

    EventTracker tracker = new EventTracker(List.of(zone));
    List<String> fired = new ArrayList<>();
    // These numbers were inside the zone before the file was converted.
    tracker.update(0.0, 9.0, 0.0, new Pose2d(3.0, 1.75, new Rotation2d()), fired::add);
    assertEquals(List.of(), fired);
    Pose2d robotInZone =
        FieldCoordinateSystem.blueWallToCenterRed(
            new Pose2d(3.2, 1.6, new Rotation2d()), FIELD_L, FIELD_W);
    tracker.update(0.0, 9.0, 0.0, robotInZone, fired::add);
    assertEquals(List.of("zone"), fired);
  }

  @Test
  void redSampleOfConvertedFileMatchesTheBlueWallFlip() {
    AutoPath centered = PathImporter.importPathJson(file(null), "legacy");
    AutoPath blueWall =
        PathImporter.importPathJson(file(null), "legacy", 3.5, FieldCoordinateSystem.CENTER_RED)
            .withAllianceFlipper(
                new AllianceFlipper(
                    FIELD_L,
                    FIELD_W,
                    AllianceFlipper.FlipMode.ROTATIONAL_180,
                    FieldCoordinateSystem.BLUE_WALL));

    TrajectorySample expected = blueWall.sampleAt(0.3, true).orElseThrow();
    TrajectorySample actual = centered.sampleAt(0.3, true).orElseThrow();
    Pose2d physical = FieldCoordinateSystem.centerRedToBlueWall(actual.pose(), FIELD_L, FIELD_W);
    assertPose(
        expected.pose().getX(),
        expected.pose().getY(),
        expected.pose().getRotation().getRadians(),
        physical);
    ChassisVelocities velocities =
        FieldCoordinateSystem.rotateFieldVelocities180(actual.fieldVelocities());
    assertVelocities(
        expected.fieldVelocities().vx,
        expected.fieldVelocities().vy,
        expected.fieldVelocities().omega,
        velocities);
  }

  /** Compares headings by their difference, so that -180 and 180 degrees count as equal. */
  private static void assertPose(double x, double y, double headingRad, Pose2d actual) {
    assertEquals(x, actual.getX(), 1e-9);
    assertEquals(y, actual.getY(), 1e-9);
    assertEquals(0.0, actual.getRotation().minus(new Rotation2d(headingRad)).getRadians(), 1e-9);
  }

  private static void assertVelocities(
      double vx, double vy, double omega, ChassisVelocities actual) {
    assertEquals(vx, actual.vx, 1e-9);
    assertEquals(vy, actual.vy, 1e-9);
    assertEquals(omega, actual.omega, 1e-9);
  }
}
