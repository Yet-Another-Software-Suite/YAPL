// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.AllianceFlipper;
import yapl.core.events.PathEvent;

class PathImporterTest {

  @Test
  void importPathJsonParsesNativeYaplStudioSchemaWithAllEventTypes() {
    String json =
        """
        {
          "name": "BlueCycle",
          "constraints": { "maxVelocityMps": 4.0 },
          "waypoints": [
            { "x": 2.0, "y": 4.0, "headingDeg": 0.0 },
            { "x": 6.0, "y": 4.0, "headingDeg": 90.0 }
          ],
          "events": [
            { "name": "DeployIntake", "triggerType": "PROGRESS_RATIO", "value": 0.25 },
            { "name": "SpinUp", "triggerType": "REMAINING_DISTANCE_METERS", "value": 1.2 },
            { "name": "Score", "triggerType": "ELAPSED_TIME", "value": 0.8 },
            { "name": "ZoneCheck", "triggerType": "POSE_RADIUS", "x": 4.0, "y": 4.0, "radius": 0.6 }
          ]
        }
        """;

    AutoPath path = PathImporter.importPathJson(json, "fallback");

    assertEquals("BlueCycle", path.name());
    assertEquals(2, path.waypoints().size());
    assertEquals(4, path.events().size());
    assertEquals(PathEvent.TriggerType.PROGRESS_RATIO, path.events().get(0).triggerType());
    assertEquals(
        PathEvent.TriggerType.REMAINING_DISTANCE_METERS, path.events().get(1).triggerType());
    assertEquals(PathEvent.TriggerType.ELAPSED_TIME, path.events().get(2).triggerType());
    assertEquals(PathEvent.TriggerType.POSE_RADIUS, path.events().get(3).triggerType());
    // 4m from rest to rest at 3m/s^2 (never reaching the 4m/s cruise speed).
    assertEquals(restToRestSeconds(4.0), path.totalTimeSeconds(), 0.06);

    // The robot speeds up for the first half of the way and brakes for the second. After half the
    // ideal time it is halfway along, with the heading halfway turned.
    TrajectorySample mid = path.sampleAt(restToRestSeconds(4.0) / 2.0, false).orElseThrow();
    assertEquals(8.2705 - 4.0, mid.pose().getX(), 1e-2);
    assertEquals(4.0345 - 4.0, mid.pose().getY(), 1e-2);
    assertEquals(-135.0, mid.pose().getRotation().getDegrees(), 1.0);
  }

  @Test
  void importPathJsonParsesSampledTrajectorySchemaAndFlipsForRed() {
    String json =
        """
        {
          "name": "SampledSprint",
          "trajectory": {
            "samples": [
              { "t": 0.0, "x": 2.0, "y": 2.0, "heading": 0.0, "vx": 2.0, "vy": 0.0, "omega": 0.0 },
              { "t": 1.0, "x": 4.0, "y": 2.0, "heading": 0.0, "vx": 2.0, "vy": 0.0, "omega": 0.0 }
            ]
          }
        }
        """;

    AutoPath path = PathImporter.importPathJson(json, "fallback");
    assertEquals("SampledSprint", path.name());
    assertEquals(1.0, path.totalTimeSeconds(), 1e-6);

    TrajectorySample blueMid = path.sampleAt(0.5, false).orElseThrow();
    assertEquals(8.2705 - 3.0, blueMid.pose().getX(), 1e-6);
    assertEquals(-2.0, blueMid.fieldVelocities().vx, 1e-6);

    TrajectorySample redMid = path.sampleAt(0.5, true).orElseThrow();
    assertEquals(-(8.2705 - 3.0), redMid.pose().getX(), 1e-6);
    assertEquals(-(4.0345 - 2.0), redMid.pose().getY(), 1e-6);
    assertEquals(2.0, redMid.fieldVelocities().vx, 1e-6);
  }

  @Test
  void importPathJsonParsesAnchorWaypointSchema() {
    String json =
        """
        {
          "idealStartingState": { "rotation": 15.0 },
          "goalEndState": { "rotation": -45.0 },
          "globalConstraints": { "maxVelocity": 3.0 },
          "waypoints": [
            { "anchor": { "x": 1.5, "y": 3.0 } },
            { "anchor": { "x": 4.5, "y": 3.0 } }
          ]
        }
        """;

    AutoPath path = PathImporter.importPathJson(json, "AnchorPath");
    assertEquals("AnchorPath", path.name());
    assertEquals(-165.0, path.waypoints().get(0).getRotation().getDegrees(), 1e-6);
    assertEquals(135.0, path.waypoints().get(1).getRotation().getDegrees(), 1e-6);
    assertEquals(restToRestSeconds(3.0), path.totalTimeSeconds(), 0.06);
  }

  @Test
  void importPathFromFileParsesGenericPoseArray(@TempDir Path tempDir) throws IOException {
    Path file = tempDir.resolve("custom_route.json");
    Files.writeString(file, "[[1.0, 2.0, 0.0], [5.0, 2.0, 0.0]]");

    AutoPath path = PathImporter.importPath(file, 4.0);
    assertEquals("custom_route", path.name());
    assertEquals(2, path.waypoints().size());
    assertEquals(restToRestSeconds(4.0), path.totalTimeSeconds(), 0.06);
    assertTrue(path.sampleAt(0.5, false).isPresent());
  }

  @Test
  void fromBlueOriginSamplerFlipsPoseAndVelocityForMirrorX() {
    AllianceFlipper mirror = new AllianceFlipper(16.54, 8.21, AllianceFlipper.FlipMode.MIRROR_X);
    TrajectorySource src =
        PathImporter.fromBlueOriginSampler(
            2.0,
            mirror,
            t ->
                Optional.of(
                    new TrajectorySample(
                        t,
                        new Pose2d(5.27, 1.605, Rotation2d.fromDegrees(180.0)),
                        new ChassisVelocities(-1.5, -0.5, 0.2))));

    TrajectorySample red = src.sampleAt(0.5, true).orElseThrow();
    assertEquals(-5.27, red.pose().getX(), 1e-6);
    assertEquals(1.605, red.pose().getY(), 1e-6);
    assertEquals(1.5, red.fieldVelocities().vx, 1e-6);
    assertEquals(-0.5, red.fieldVelocities().vy, 1e-6);
    assertEquals(-0.2, red.fieldVelocities().omega, 1e-6);
  }

  @Test
  void importPathJsonRejectsUnrecognizedSchema() {
    assertThrows(
        IllegalArgumentException.class,
        () -> PathImporter.importPathJson("{\"hello\": 123}", "bad"));
  }

  @Test
  void importPathJsonReadsYaplStudioExport() {
    // The format YAPL Studio's Export / Import dialog writes.
    String json =
        """
        {
          "version": "2027.0.0-alpha8",
          "format": "yapl-path",
          "name": "north_loop",
          "robotConfig": { "len": 0.72, "wid": 0.72, "maxVel": 2.0, "maxAccel": 2.0 },
          "waypoints": [
            { "xMeters": 2.2, "yMeters": 4.03, "headingDeg": 0, "maxVelocityMps": 2.0 },
            { "xMeters": 3.4, "yMeters": 5.55, "headingDeg": 0, "maxVelocityMps": 2.0 },
            { "xMeters": 6.0, "yMeters": 5.55, "headingDeg": 0, "maxVelocityMps": 2.0 },
            { "xMeters": 6.8, "yMeters": 4.03, "headingDeg": 180, "maxVelocityMps": 2.0 }
          ],
          "events": []
        }
        """;

    AutoPath path = PathImporter.importPathJson(json, "fallback");

    assertEquals("north_loop", path.name());
    assertEquals(4, path.waypoints().size());
    // The file names no fieldCoordinateSystem, so it is read as BLUE_WALL and converted.
    assertEquals(8.2705 - 3.4, path.waypoints().get(1).getX(), 1e-9);
    assertEquals(4.0345 - 5.55, path.waypoints().get(1).getY(), 1e-9);
    assertEquals(2.0, path.cruiseSpeedMps(), 1e-9);
    double fastest = 0.0;
    for (TrajectorySample s : path.samples()) {
      fastest = Math.max(fastest, Math.hypot(s.fieldVelocities().vx, s.fieldVelocities().vy));
    }
    assertTrue(fastest <= 2.0 + 1e-9, "never faster than the Studio max velocity");
  }

  /** Time to drive {@code meters} from rest to rest at {@link AutoPath#DEFAULT_ACCEL_MPS2}. */
  private static double restToRestSeconds(double meters) {
    return 2.0 * Math.sqrt(meters / AutoPath.DEFAULT_ACCEL_MPS2);
  }
}
