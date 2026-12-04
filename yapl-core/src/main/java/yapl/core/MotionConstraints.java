// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

/** Immutable kinematic limits and arrival tolerances for YAPL motion tracking. */
public record MotionConstraints(
    double maxLinearMps,
    double maxLinearAccelMps2,
    double maxAngularRadPerSec,
    double maxAngularAccelRadPerSec2,
    double positionToleranceMeters,
    double headingToleranceRad,
    double terminalHandoffRadiusMeters,
    double stallTimeoutSeconds) {

  public MotionConstraints {
    requirePositiveFinite(maxLinearMps, "maxLinearMps");
    requirePositiveFinite(maxLinearAccelMps2, "maxLinearAccelMps2");
    requirePositiveFinite(maxAngularRadPerSec, "maxAngularRadPerSec");
    requirePositiveFinite(maxAngularAccelRadPerSec2, "maxAngularAccelRadPerSec2");
    requirePositiveFinite(positionToleranceMeters, "positionToleranceMeters");
    requirePositiveFinite(headingToleranceRad, "headingToleranceRad");
    requireNonNegativeFinite(terminalHandoffRadiusMeters, "terminalHandoffRadiusMeters");
    requireNonNegativeFinite(stallTimeoutSeconds, "stallTimeoutSeconds");
  }

  public static MotionConstraints defaultSwerve() {
    return new MotionConstraints(
        4.5,
        6.0,
        Math.toRadians(360.0),
        Math.toRadians(720.0),
        0.04,
        Math.toRadians(2.5),
        1.0,
        5.0);
  }

  private static void requirePositiveFinite(double value, String name) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(name + " must be finite and positive");
    }
  }

  private static void requireNonNegativeFinite(double value, String name) {
    if (!Double.isFinite(value) || value < 0.0) {
      throw new IllegalArgumentException(name + " must be finite and non-negative");
    }
  }
}
