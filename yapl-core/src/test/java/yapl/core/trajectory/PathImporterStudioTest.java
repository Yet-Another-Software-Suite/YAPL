// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import yapl.core.events.PathEvent;

/** Reads files with the field names that buildYaplJson() in studio/index.html writes. */
class PathImporterStudioTest {
  private static AutoPath studioFile(String waypoints, String events) {
    return PathImporter.importPathJson(
        """
        {
          "format": "yapl-path",
          "name": "studio",
          "fieldCoordinateSystem": "CENTER_RED",
          "robotConfig": { "maxVel": 3.0, "maxAccel": 3.0 },
          "waypoints": [%s],
          "events": [%s]
        }
        """
            .formatted(waypoints, events),
        "fallback");
  }

  private static String waypoint(double x, String extra) {
    return "{ \"xMeters\": " + x + ", \"yMeters\": 1.0, \"headingDeg\": 0" + extra + " }";
  }

  private static final String STRAIGHT = waypoint(1, "") + "," + waypoint(7, "");

  /** Top speed among the samples with {@code from < x < to}. */
  private static double fastest(AutoPath path, double from, double to) {
    return path.samples().stream()
        .filter(s -> s.pose().getX() > from && s.pose().getX() < to)
        .mapToDouble(s -> Math.hypot(s.fieldVelocities().vx, s.fieldVelocities().vy))
        .max()
        .orElseThrow();
  }

  @Test
  void readsEveryEventTrigger() {
    List<PathEvent> events =
        studioFile(
                STRAIGHT,
                """
                { "name": "a", "triggerType": "PROGRESS_RATIO", "threshold": 0.94 },
                { "name": "b", "triggerType": "REMAINING_DISTANCE_METERS", "threshold": 3.2 },
                { "name": "c", "triggerType": "ELAPSED_TIME", "threshold": 0.15 },
                { "name": "d", "triggerType": "POSE_RADIUS",
                  "pose": { "xMeters": 4.65, "yMeters": 0.85 }, "radiusMeters": 0.75 }
                """)
            .events();

    assertEquals(4, events.size());
    assertEquals(0.94, events.get(0).threshold(), 1e-9);
    assertEquals(3.2, events.get(1).threshold(), 1e-9);
    assertEquals(0.15, events.get(2).threshold(), 1e-9);
    assertEquals(4.65, events.get(3).triggerPose().getX(), 1e-9);
    assertEquals(0.85, events.get(3).triggerPose().getY(), 1e-9);
    assertEquals(0.75, events.get(3).poseRadiusMeters(), 1e-9);
  }

  @Test
  void rejectsAZoneWithoutAPosition() {
    String zone = "{ \"name\": \"d\", \"triggerType\": \"POSE_RADIUS\", \"radiusMeters\": 0.75 }";
    IllegalArgumentException e =
        assertThrows(IllegalArgumentException.class, () -> studioFile(STRAIGHT, zone));
    assertTrue(e.getMessage().contains("events[0].x"), e.getMessage());
  }

  @Test
  void slowWaypointSlowsTheSegmentsNextToIt() {
    AutoPath path =
        studioFile(
            waypoint(1, ", \"maxVelocityMps\": 3.0")
                + ","
                + waypoint(5, ", \"maxVelocityMps\": 3.0")
                + ","
                + waypoint(7, ", \"maxVelocityMps\": 0.5"),
            "");
    assertTrue(fastest(path, 1, 4.9) > 2.5, "the first segment stays fast");
    assertEquals(0.5, fastest(path, 5.01, 7.0), 1e-6);
    assertEquals(3.0, path.cruiseSpeedMps(), 1e-9);
  }

  @Test
  void ignoresMissingOrUnusableWaypointSpeeds() {
    double expected = studioFile(STRAIGHT, "").totalTimeSeconds();
    for (String speed : List.of("0", "-1", "null", "\"2\"", "99")) {
      String extra = ", \"maxVelocityMps\": " + speed;
      AutoPath path = studioFile(waypoint(1, extra) + "," + waypoint(7, extra), "");
      assertEquals(expected, path.totalTimeSeconds(), 1e-9, "maxVelocityMps " + speed);
    }
  }
}
