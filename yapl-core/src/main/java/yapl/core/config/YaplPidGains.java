// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

/**
 * Immutable PID controller gains shared across PathPlanner, BLine, Choreo, and YAPL.
 *
 * @param kP proportional gain (finite, &gt;= 0)
 * @param kI integral gain (finite, &gt;= 0)
 * @param kD derivative gain (finite, &gt;= 0)
 * @param iZone integral accumulation zone (finite, &gt;= 0; 0 disables clamping)
 */
public record YaplPidGains(double kP, double kI, double kD, double iZone) {

  /** All-zero gains constant. */
  public static final YaplPidGains ZERO = new YaplPidGains(0.0, 0.0, 0.0, 0.0);

  /** Creates PID gains with {@code iZone = 0.0}. */
  public YaplPidGains(double kP, double kI, double kD) {
    this(kP, kI, kD, 0.0);
  }

  public YaplPidGains {
    requireNonNegativeFinite(kP, "kP");
    requireNonNegativeFinite(kI, "kI");
    requireNonNegativeFinite(kD, "kD");
    requireNonNegativeFinite(iZone, "iZone");
  }

  private static void requireNonNegativeFinite(double value, String name) {
    if (!Double.isFinite(value) || value < 0.0) {
      throw new IllegalArgumentException(name + " must be finite and >= 0, got " + value);
    }
  }
}
