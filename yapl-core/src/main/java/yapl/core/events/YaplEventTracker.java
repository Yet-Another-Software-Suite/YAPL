// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.events;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Objects;
import java.util.function.Consumer;
import org.wpilib.math.geometry.Pose2d;

/**
 * Per-path runtime tracker that evaluates a list of {@link YaplPathEvent} markers each loop tick
 * and fires each triggered event name exactly once per run.
 */
public final class YaplEventTracker {

  private final List<YaplPathEvent> events;
  private final boolean[] fired;

  public YaplEventTracker(List<YaplPathEvent> events) {
    this.events = List.copyOf(Objects.requireNonNull(events, "events must not be null"));
    this.fired = new boolean[this.events.size()];
  }

  /** Resets all fired flags so the same path event list can be run again. */
  public void reset() {
    Arrays.fill(fired, false);
  }

  /**
   * Evaluates all unfired events on this tick and invokes {@code onTriggered} with each newly
   * triggered event name.
   *
   * @return number of newly fired events on this tick
   */
  public int update(
      double progressRatio,
      double remainingDistanceMeters,
      double elapsedSeconds,
      Pose2d currentPose,
      Consumer<String> onTriggered) {
    Objects.requireNonNull(onTriggered, "onTriggered must not be null");
    int newlyFired = 0;
    for (int i = 0; i < events.size(); i++) {
      if (fired[i]) {
        continue;
      }
      YaplPathEvent event = events.get(i);
      if (event.isTriggered(progressRatio, remainingDistanceMeters, elapsedSeconds, currentPose)) {
        fired[i] = true;
        onTriggered.accept(event.eventName());
        newlyFired++;
      }
    }
    return newlyFired;
  }

  /** Returns the names of all events that have already fired during this run. */
  public List<String> firedEventNames() {
    List<String> out = new ArrayList<>();
    for (int i = 0; i < events.size(); i++) {
      if (fired[i]) {
        out.add(events.get(i).eventName());
      }
    }
    return out;
  }
}
