// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.events;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class YaplPathEventsAndRegistryTest {

  @Test
  void registryExportsAllRegisteredCommandsToMultipleExternalPathers() {
    YaplEventRegistry<String> registry = new YaplEventRegistry<>();
    registry
        .register("deployIntake", () -> "INTAKE_CMD")
        .register("spinUpShooter", () -> "SHOOTER_CMD");

    Map<String, String> pathPlannerMap = new LinkedHashMap<>();
    Map<String, String> blineMap = new LinkedHashMap<>();
    Map<String, String> choreoMap = new LinkedHashMap<>();

    assertEquals(2, registry.bindAllTo(pathPlannerMap::put));
    assertEquals(2, registry.bindAllTo(blineMap::put));
    assertEquals(2, registry.bindAllTo(choreoMap::put));

    assertEquals(pathPlannerMap, blineMap);
    assertEquals(pathPlannerMap, choreoMap);
    assertEquals("INTAKE_CMD", pathPlannerMap.get("deployIntake"));
  }

  @Test
  void trackerFiresProgressDistanceTimeAndPoseEventsExactlyOnce() {
    Pose2d scoreZone = new Pose2d(5.0, 4.0, new Rotation2d());
    YaplEventTracker tracker =
        new YaplEventTracker(
            List.of(
                YaplPathEvent.atTime(0.0, "deployIntake"),
                YaplPathEvent.atProgress(0.4, "spinUpShooter"),
                YaplPathEvent.atRemainingDistance(1.5, "raiseArm"),
                YaplPathEvent.atPose(scoreZone, 0.35, "releasePiece")));

    List<String> fired = new ArrayList<>();
    tracker.update(0.05, 4.0, 0.02, new Pose2d(1.0, 1.0, new Rotation2d()), fired::add);
    assertEquals(List.of("deployIntake"), fired);

    tracker.update(0.45, 2.5, 0.60, new Pose2d(2.8, 2.5, new Rotation2d()), fired::add);
    assertEquals(List.of("deployIntake", "spinUpShooter"), fired);

    tracker.update(0.80, 1.2, 1.40, new Pose2d(4.0, 3.6, new Rotation2d()), fired::add);
    assertEquals(List.of("deployIntake", "spinUpShooter", "raiseArm"), fired);

    tracker.update(0.99, 0.1, 1.95, new Pose2d(4.9, 4.0, new Rotation2d()), fired::add);
    assertEquals(List.of("deployIntake", "spinUpShooter", "raiseArm", "releasePiece"), fired);

    // Second tick at goal does not re-fire already triggered events.
    assertEquals(0, tracker.update(1.0, 0.0, 2.0, scoreZone, fired::add));

    tracker.reset();
    assertTrue(tracker.firedEventNames().isEmpty());
  }

  @Test
  void pathEventRejectsInvalidThresholds() {
    assertThrows(IllegalArgumentException.class, () -> YaplPathEvent.atProgress(1.5, "bad"));
    assertThrows(
        IllegalArgumentException.class, () -> YaplPathEvent.atRemainingDistance(-0.1, "bad"));
    assertThrows(IllegalArgumentException.class, () -> YaplPathEvent.atTime(-1.0, "bad"));
    assertThrows(
        IllegalArgumentException.class,
        () -> YaplPathEvent.atPose(new Pose2d(), 0.0, "bad"));
  }
}
