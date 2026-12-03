// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

/**
 * Immutable default motion limits and completion tolerances shared across external path generators, external polyline planners,
 * external trajectory generators, and YAPL.
 *
 * @param maxLinearVelocityMps default maximum linear velocity in m/s (&gt; 0)
 * @param maxLinearAccelerationMps2 default maximum linear acceleration in m/s^2 (&gt; 0)
 * @param maxAngularVelocityRadPerSec default maximum angular velocity in rad/s (&gt; 0)
 * @param maxAngularAccelerationRadPerSec2 default maximum angular acceleration in rad/s^2 (&gt; 0)
 * @param nominalVoltage nominal battery voltage in volts (&gt; 0, typically 12.0 V)
 * @param endTranslationToleranceMeters final translation completion tolerance in meters (&gt; 0)
 * @param endRotationToleranceRad final rotation completion tolerance in radians (&gt; 0)
 * @param intermediateHandoffRadiusMeters intermediate waypoint handoff radius in meters (&gt; 0)
 */
public record YaplMotionProfile(
    double maxLinearVelocityMps,
    double maxLinearAccelerationMps2,
    double maxAngularVelocityRadPerSec,
    double maxAngularAccelerationRadPerSec2,
    double nominalVoltage,
    double endTranslationToleranceMeters,
    double endRotationToleranceRad,
    double intermediateHandoffRadiusMeters) {

  /** Standard nominal FRC battery voltage in volts. */
  public static final double DEFAULT_NOMINAL_VOLTAGE = 12.0;

  /** Default final translation tolerance in meters (3 cm). */
  public static final double DEFAULT_END_TRANSLATION_TOLERANCE_METERS = 0.03;

  /** Default final rotation tolerance in radians (2 degrees). */
  public static final double DEFAULT_END_ROTATION_TOLERANCE_RAD = Math.toRadians(2.0);

  /** Default intermediate handoff radius in meters (matching external polyline planners defaults). */
  public static final double DEFAULT_INTERMEDIATE_HANDOFF_RADIUS_METERS = 0.45;

  public YaplMotionProfile {
    requirePositiveFinite(maxLinearVelocityMps, "maxLinearVelocityMps");
    requirePositiveFinite(maxLinearAccelerationMps2, "maxLinearAccelerationMps2");
    requirePositiveFinite(maxAngularVelocityRadPerSec, "maxAngularVelocityRadPerSec");
    requirePositiveFinite(maxAngularAccelerationRadPerSec2, "maxAngularAccelerationRadPerSec2");
    requirePositiveFinite(nominalVoltage, "nominalVoltage");
    requirePositiveFinite(endTranslationToleranceMeters, "endTranslationToleranceMeters");
    requirePositiveFinite(endRotationToleranceRad, "endRotationToleranceRad");
    requirePositiveFinite(intermediateHandoffRadiusMeters, "intermediateHandoffRadiusMeters");
  }

  /** Returns default maximum angular velocity in degrees per second (external path generators/external polyline planners unit). */
  public double maxAngularVelocityDegPerSec() {
    return Math.toDegrees(maxAngularVelocityRadPerSec);
  }

  /**
   * Returns default maximum angular acceleration in degrees per second squared (external path generators/external polyline planners
   * unit).
   */
  public double maxAngularAccelerationDegPerSec2() {
    return Math.toDegrees(maxAngularAccelerationRadPerSec2);
  }

  /** Returns final rotation completion tolerance in degrees (external polyline planners unit). */
  public double endRotationToleranceDeg() {
    return Math.toDegrees(endRotationToleranceRad);
  }

  private static void requirePositiveFinite(double value, String name) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(name + " must be finite and > 0, got " + value);
    }
  }
}
