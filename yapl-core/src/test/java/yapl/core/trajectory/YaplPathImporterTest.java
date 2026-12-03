// Copyright (c) 2026 Yet Another Pathing Library (YAPL) Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.AllianceFlipper;
import yapl.core.events.YaplPathEvent;

class YaplPathImporterTest {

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

    YaplPath path = YaplPathImporter.importPathJson(json, "fallback");

    assertEquals("BlueCycle", path.name());
    assertEquals(2, path.waypoints().size());
    assertEquals(4, path.events().size());
    assertEquals(YaplPathEvent.TriggerType.PROGRESS_RATIO, path.events().get(0).triggerType());
    assertEquals(
        YaplPathEvent.TriggerType.REMAINING_DISTANCE_METERS, path.events().get(1).triggerType());
    assertEquals(YaplPathEvent.TriggerType.ELAPSED_TIME, path.events().get(2).triggerType());
    assertEquals(YaplPathEvent.TriggerType.POSE_RADIUS, path.events().get(3).triggerType());
    assertEquals(1.0, path.totalTimeSeconds(), 1e-3);

    TrajectorySample mid = path.sampleAt(0.5, false).orElseThrow();
    assertEquals(4.0, mid.pose().getX(), 1e-2);
    assertEquals(4.0, mid.pose().getY(), 1e-2);
    assertEquals(45.0, mid.pose().getRotation().getDegrees(), 1.0);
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

    YaplPath path = YaplPathImporter.importPathJson(json, "fallback");
    assertEquals("SampledSprint", path.name());
    assertEquals(1.0, path.totalTimeSeconds(), 1e-6);

    TrajectorySample blueMid = path.sampleAt(0.5, false).orElseThrow();
    assertEquals(3.0, blueMid.pose().getX(), 1e-6);
    assertEquals(2.0, blueMid.feedforwardVelocity().vxMetersPerSecond, 1e-6);

    TrajectorySample redMid = path.sampleAt(0.5, true).orElseThrow();
    assertEquals(16.54 - 3.0, redMid.pose().getX(), 1e-6);
    assertEquals(8.21 - 2.0, redMid.pose().getY(), 1e-6);
    assertEquals(-2.0, redMid.feedforwardVelocity().vxMetersPerSecond, 1e-6);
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

    YaplPath path = YaplPathImporter.importPathJson(json, "AnchorPath");
    assertEquals("AnchorPath", path.name());
    assertEquals(15.0, path.waypoints().get(0).getRotation().getDegrees(), 1e-6);
    assertEquals(-45.0, path.waypoints().get(1).getRotation().getDegrees(), 1e-6);
    assertEquals(1.0, path.totalTimeSeconds(), 1e-3);
  }

  @Test
  void importPathFromFileParsesGenericPoseArray(@TempDir Path tempDir) throws IOException {
    Path file = tempDir.resolve("custom_route.json");
    Files.writeString(file, "[[1.0, 2.0, 0.0], [5.0, 2.0, 0.0]]");

    YaplPath path = YaplPathImporter.importPath(file, 4.0);
    assertEquals("custom_route", path.name());
    assertEquals(2, path.waypoints().size());
    assertEquals(1.0, path.totalTimeSeconds(), 1e-3);
    assertTrue(path.sampleAt(0.5, false).isPresent());
  }

  @Test
  void fromBlueOriginSamplerFlipsPoseAndVelocityForMirrorX() {
    AllianceFlipper mirror =
        new AllianceFlipper(16.54, 8.21, AllianceFlipper.FlipMode.MIRROR_X);
    TrajectorySource src =
        YaplPathImporter.fromBlueOriginSampler(
            2.0,
            mirror,
            t ->
                Optional.of(
                    new TrajectorySample(
                        t,
                        new Pose2d(3.0, 2.5, Rotation2d.kZero),
                        new ChassisVelocities(1.5, 0.5, 0.2))));

    TrajectorySample red = src.sampleAt(0.5, true).orElseThrow();
    assertEquals(16.54 - 3.0, red.pose().getX(), 1e-6);
    assertEquals(2.5, red.pose().getY(), 1e-6);
    assertEquals(-1.5, red.feedforwardVelocity().vxMetersPerSecond, 1e-6);
    assertEquals(0.5, red.feedforwardVelocity().vyMetersPerSecond, 1e-6);
    assertEquals(-0.2, red.feedforwardVelocity().omegaRadiansPerSecond, 1e-6);
  }

  @Test
  void importPathJsonRejectsUnrecognizedSchema() {
    assertThrows(
        IllegalArgumentException.class,
        () -> YaplPathImporter.importPathJson("{\"hello\": 123}", "bad"));
  }
}
