// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.telemetry;

/**
 * Controls how much NT4 and {@code DataLog} telemetry YAPL publishes each loop, matching YAMS's
 * 3-tier verbosity model.
 */
public enum TelemetryVerbosity {
  /** Dashboard essentials: state, goal pose, distance to goal, and cross-track error. */
  LOW,
  /** Adds current pose, commanded chassis velocities, and pathfinder replan diagnostics. */
  MID,
  /**
   * Adds live-tunable NT4 entries for {@code MotionConstraints} applied in {@code
   * updateTelemetry()}.
   */
  HIGH
}
