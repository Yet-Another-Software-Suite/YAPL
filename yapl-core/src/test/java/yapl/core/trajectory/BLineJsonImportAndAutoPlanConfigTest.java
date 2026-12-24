// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.DegreesPerSecondPerSecond;
import static org.wpilib.units.Units.FeetPerSecond;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yapl.core.MotionConstraints;
import yapl.core.events.PathEvent;

final class BLineJsonImportAndAutoPlanConfigTest {

  private static final String SAMPLE_BLINE_JSON =
      """
      {
        "path_elements": [
          {
            "type": "waypoint",
            "translation_target": { "x_meters": 4.0, "y_meters": 2.0 },
            "rotation_target": { "rotation_radians": 0.0, "profiled_rotation": true }
          },
          { "type": "event_trigger", "t_ratio": 0.4, "lib_key": "deployIntake" },
          { "type": "event_trigger", "t_ratio": 0.6, "lib_key": "" },
          { "type": "translation", "x_meters": 6.0, "y_meters": 2.8 },
          { "type": "rotation", "rotation_radians": 1.5708, "t_ratio": 0.5 },
          {
            "type": "waypoint",
            "translation_target": { "x_meters": 7.5, "y_meters": 3.4 },
            "rotation_target": { "rotation_radians": 1.5708, "profiled_rotation": true }
          }
        ],
        "constraints": {
          "max_velocity_meters_per_sec": [
            { "value": 3.5, "start_ordinal": 0, "end_ordinal": 1 },
            { "value": 1.5, "start_ordinal": 2, "end_ordinal": 2 }
          ]
        }
      }
      """;

  @Test
  void importsBLinePathElementsEventsAndVelocityConstraints() {
    AutoPath path = PathImporter.fromBLineJson(SAMPLE_BLINE_JSON, "score-left");
    assertEquals("score-left", path.name());
    assertEquals(3, path.waypoints().size());
    assertEquals(8.2705 - 4.0, path.waypoints().get(0).getX(), 1e-6);
    assertEquals(4.0345 - 2.0, path.waypoints().get(0).getY(), 1e-6);
    assertEquals(8.2705 - 6.0, path.waypoints().get(1).getX(), 1e-6);
    assertEquals(1.5708 - Math.PI, path.waypoints().get(1).getRotation().getRadians(), 1e-4);
    assertEquals(8.2705 - 7.5, path.waypoints().get(2).getX(), 1e-6);
    assertEquals(1, path.events().size());
    assertEquals("deployIntake", path.events().get(0).eventName());
    assertEquals(0.2, path.events().get(0).threshold(), 1e-6);
    assertTrue(path.totalTimeSeconds() > 0.5);
  }

  @Test
  void motionConstraintsAndPathEventMeasureOverloadsConvertCleanly() {
    MotionConstraints built =
        MotionConstraints.builder()
            .maxLinearVelocity(FeetPerSecond.of(15.0))
            .maxLinearAcceleration(MetersPerSecondPerSecond.of(8.0))
            .maxAngularVelocity(DegreesPerSecond.of(540.0))
            .maxAngularAcceleration(DegreesPerSecondPerSecond.of(900.0))
            .positionTolerance(Inches.of(2.0))
            .headingTolerance(Degrees.of(3.0))
            .terminalHandoffRadius(Meters.of(0.75))
            .stallTimeout(Seconds.of(4.0))
            .build();
    assertEquals(FeetPerSecond.of(15.0).in(MetersPerSecond), built.maxLinearMps(), 1e-6);
    assertEquals(Inches.of(2.0).in(Meters), built.positionToleranceMeters(), 1e-6);
    assertEquals(Math.toRadians(3.0), built.headingToleranceRad(), 1e-6);

    PathEvent distEvent = PathEvent.atRemainingDistance(Inches.of(12.0), "spinUp");
    assertEquals(Inches.of(12.0).in(Meters), distEvent.threshold(), 1e-6);
    PathEvent timeEvent = PathEvent.atTime(Seconds.of(1.25), "shoot");
    assertEquals(1.25, timeEvent.threshold(), 1e-6);
    PathEvent poseEvent =
        PathEvent.atPose(new Pose2d(2.0, 3.0, new Rotation2d()), Meters.of(0.5), "zone");
    assertEquals(0.5, poseEvent.poseRadiusMeters(), 1e-6);
  }

  @Test
  void autoPlanConfigBuilderSetsCustomOptionsCleanly() {
    List<String> fired = new ArrayList<>();
    MotionConstraints constraints = MotionConstraints.defaultSwerve();
    AutoPlanConfig cfg =
        AutoPlanConfig.builder()
            .withConstraints(constraints)
            .withOnEvent(fired::add)
            .withStopAtEnd(false)
            .withCommandName("Score Left Auto")
            .build();
    cfg.onEvent().accept("deployIntake");
    assertEquals(constraints, cfg.constraints());
    assertEquals(List.of("deployIntake"), fired);
    assertFalse(cfg.stopAtEnd());
    assertEquals("Score Left Auto", cfg.commandName());
  }
}
