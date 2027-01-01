// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.events;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yapl.core.trajectory.AutoPath;
import yapl.core.trajectory.PathImporter;

/**
 * Firing order of {@link EventTracker}. The tracker does not sort by time: events that become due on
 * the same tick fire in the order they were declared.
 */
class YaplEventMarkerOrderingTest {

  // A power of two, so every tick time and marker time below is exact in binary.
  private static final double TICK_SECONDS = 1.0 / 64.0;
  private static final Pose2d ORIGIN = new Pose2d();

  private record Firing(String name, double seconds) {}

  /** Calls the tracker once, with elapsed time as the only trigger input that changes. */
  private static void tickAt(EventTracker tracker, double seconds, List<String> fired) {
    tracker.update(0.0, 100.0, seconds, ORIGIN, fired::add);
  }

  @Test
  void timeMarkersFireInTimestampOrderWhateverTheirDeclarationOrder() {
    EventTracker tracker =
        new EventTracker(
            List.of(
                PathEvent.atTime(1.5, "third"),
                PathEvent.atTime(0.25, "first"),
                PathEvent.atTime(2.0, "fourth"),
                PathEvent.atTime(0.75, "second")));

    List<Firing> firings = new ArrayList<>();
    for (int tick = 0; tick <= 192; tick++) {
      double t = tick * TICK_SECONDS;
      tracker.update(0.0, 100.0, t, ORIGIN, name -> firings.add(new Firing(name, t)));
    }

    assertEquals(
        List.of(
            new Firing("first", 0.25),
            new Firing("second", 0.75),
            new Firing("third", 1.5),
            new Firing("fourth", 2.0)),
        firings);
  }

  @Test
  void aMarkerBetweenTicksFiresOnTheNextTickAndNeverEarly() {
    EventTracker tracker = new EventTracker(List.of(PathEvent.atTime(0.5, "marker")));
    List<String> fired = new ArrayList<>();

    tickAt(tracker, Math.nextDown(0.5), fired);
    assertEquals(List.of(), fired);

    tickAt(tracker, 0.5 + TICK_SECONDS, fired);
    assertEquals(List.of("marker"), fired);
  }

  @Test
  void aClockThatStepsBackDoesNotFireAMarkerAgain() {
    EventTracker tracker =
        new EventTracker(List.of(PathEvent.atTime(0.25, "a"), PathEvent.atTime(0.5, "b")));
    List<String> fired = new ArrayList<>();

    for (double t : new double[] {0.25, 0.0, 0.25, 0.5, 0.25, 0.5}) {
      tickAt(tracker, t, fired);
    }

    assertEquals(List.of("a", "b"), fired);
  }

  @Test
  void simultaneousMarkersFireInDeclarationOrderOnEveryRun() {
    // Names are not in alphabetical order, and one is repeated.
    EventTracker tracker =
        new EventTracker(
            List.of(
                PathEvent.atTime(1.0, "zulu"),
                PathEvent.atTime(1.0, "alpha"),
                PathEvent.atTime(1.0, "zulu"),
                PathEvent.atTime(1.0, "mike")));
    List<String> expected = List.of("zulu", "alpha", "zulu", "mike");

    for (int run = 0; run < 3; run++) {
      List<String> fired = new ArrayList<>();
      tickAt(tracker, 1.0, fired);

      assertEquals(expected, fired);
      assertEquals(expected, tracker.firedEventNames());
      tracker.reset();
    }
  }

  @Test
  void differentTriggerTypesDueOnOneTickFireInDeclarationOrder() {
    EventTracker tracker =
        new EventTracker(
            List.of(
                PathEvent.atPose(ORIGIN, 0.5, "pose"),
                PathEvent.atRemainingDistance(1.0, "distance"),
                PathEvent.atTime(1.0, "time"),
                PathEvent.atProgress(0.5, "progress")));

    List<String> fired = new ArrayList<>();
    assertEquals(4, tracker.update(0.5, 1.0, 1.0, ORIGIN, fired::add));

    assertEquals(List.of("pose", "distance", "time", "progress"), fired);
  }

  @Test
  void aTickThatPassesSeveralTimesFiresThemInDeclarationOrderNotTimeOrder() {
    EventTracker tracker =
        new EventTracker(
            List.of(PathEvent.atTime(0.75, "later"), PathEvent.atTime(0.25, "earlier")));
    List<String> fired = new ArrayList<>();

    // One slow loop goes from before both markers to after both.
    tickAt(tracker, 0.0, fired);
    tickAt(tracker, 1.0, fired);

    assertEquals(List.of("later", "earlier"), fired);
  }

  @Test
  void markersAtZeroFireOnTheFirstTickOnly() {
    EventTracker tracker =
        new EventTracker(
            List.of(PathEvent.atTime(0.0, "time"), PathEvent.atProgress(0.0, "progress")));
    List<String> fired = new ArrayList<>();

    tickAt(tracker, 0.0, fired);
    tickAt(tracker, TICK_SECONDS, fired);

    assertEquals(List.of("time", "progress"), fired);
  }

  @Test
  void negativeTimesAndOutOfRangeProgressAreRejectedNotClamped() {
    assertThrows(
        IllegalArgumentException.class, () -> PathEvent.atTime(-Double.MIN_VALUE, "early"));
    assertThrows(
        IllegalArgumentException.class,
        () -> PathEvent.atProgress(-Double.MIN_VALUE, "beforeStart"));
    assertThrows(
        IllegalArgumentException.class, () -> PathEvent.atProgress(Math.nextUp(1.0), "afterEnd"));
  }

  @Test
  void aTimeBeyondTheDurationWaitsForThatTimeWhileProgressOneFiresAtTheEnd() {
    double durationSeconds = 2.0;
    EventTracker tracker =
        new EventTracker(
            List.of(PathEvent.atTime(3.0, "late"), PathEvent.atProgress(1.0, "end")));
    List<String> fired = new ArrayList<>();

    // The follow command caps progress at 1, but not elapsed time.
    tracker.update(1.0, 0.0, durationSeconds, ORIGIN, fired::add);
    assertEquals(List.of("end"), fired);

    tracker.update(1.0, 0.0, Math.nextDown(3.0), ORIGIN, fired::add);
    assertEquals(List.of("end"), fired);

    tracker.update(1.0, 0.0, 3.0, ORIGIN, fired::add);
    assertEquals(List.of("end", "late"), fired);
  }

  @Test
  void importerClampsNegativeTimesAndProgressButKeepsTimesBeyondTheDuration() {
    String json =
        """
        {
          "name": "Clamps",
          "trajectory": {
            "samples": [
              { "t": 0.0, "x": 2.0, "y": 2.0, "heading": 0.0, "vx": 2.0, "vy": 0.0, "omega": 0.0 },
              { "t": 1.0, "x": 4.0, "y": 2.0, "heading": 0.0, "vx": 2.0, "vy": 0.0, "omega": 0.0 }
            ]
          },
          "events": [
            { "name": "negativeTime", "triggerType": "ELAPSED_TIME", "value": -0.5 },
            { "name": "lateTime", "triggerType": "ELAPSED_TIME", "value": 5.0 },
            { "name": "negativeProgress", "triggerType": "PROGRESS_RATIO", "value": -0.25 },
            { "name": "lateProgress", "triggerType": "PROGRESS_RATIO", "value": 1.5 },
            { "name": "untypedNegativeTime", "time": -1.0 }
          ]
        }
        """;

    AutoPath path = PathImporter.importPathJson(json, "fallback");

    assertEquals(1.0, path.totalTimeSeconds());
    assertEquals(
        List.of(
            PathEvent.atTime(0.0, "negativeTime"),
            PathEvent.atTime(5.0, "lateTime"),
            PathEvent.atProgress(0.0, "negativeProgress"),
            PathEvent.atProgress(1.0, "lateProgress"),
            PathEvent.atTime(0.0, "untypedNegativeTime")),
        path.events());
  }

  @Test
  void aNonFiniteClockFiresNothingAndLeavesMarkersPending() {
    EventTracker tracker = new EventTracker(List.of(PathEvent.atTime(0.0, "start")));
    List<String> fired = new ArrayList<>();
    Pose2d pose = new Pose2d(1.0, 1.0, new Rotation2d());

    for (double t : new double[] {Double.NaN, Double.POSITIVE_INFINITY}) {
      tracker.update(0.0, 100.0, t, pose, fired::add);
    }
    assertEquals(List.of(), fired);

    tickAt(tracker, 0.0, fired);
    assertEquals(List.of("start"), fired);
  }
}
