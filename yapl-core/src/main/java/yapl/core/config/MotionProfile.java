// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import java.util.Objects;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Voltage;

/**
 * Immutable default motion limits and completion tolerances for standalone YAPL.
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
public record MotionProfile(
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

  /** Default intermediate handoff radius in meters. */
  public static final double DEFAULT_INTERMEDIATE_HANDOFF_RADIUS_METERS = 0.45;

  public MotionProfile {
    requirePositiveFinite(maxLinearVelocityMps, "maxLinearVelocityMps");
    requirePositiveFinite(maxLinearAccelerationMps2, "maxLinearAccelerationMps2");
    requirePositiveFinite(maxAngularVelocityRadPerSec, "maxAngularVelocityRadPerSec");
    requirePositiveFinite(maxAngularAccelerationRadPerSec2, "maxAngularAccelerationRadPerSec2");
    requirePositiveFinite(nominalVoltage, "nominalVoltage");
    requirePositiveFinite(endTranslationToleranceMeters, "endTranslationToleranceMeters");
    requirePositiveFinite(endRotationToleranceRad, "endRotationToleranceRad");
    requirePositiveFinite(intermediateHandoffRadiusMeters, "intermediateHandoffRadiusMeters");
  }

  /** Creates a motion profile from strongly typed WPILib measures using default tolerances. */
  public static MotionProfile of(
      LinearVelocity maxLinearVelocity,
      LinearAcceleration maxLinearAcceleration,
      AngularVelocity maxAngularVelocity,
      AngularAcceleration maxAngularAcceleration) {
    return of(
        maxLinearVelocity,
        maxLinearAcceleration,
        maxAngularVelocity,
        maxAngularAcceleration,
        Units.Volts.of(DEFAULT_NOMINAL_VOLTAGE),
        Units.Meters.of(DEFAULT_END_TRANSLATION_TOLERANCE_METERS),
        Units.Radians.of(DEFAULT_END_ROTATION_TOLERANCE_RAD),
        Units.Meters.of(DEFAULT_INTERMEDIATE_HANDOFF_RADIUS_METERS));
  }

  /** Creates a motion profile from strongly typed WPILib measures for all physical quantities. */
  public static MotionProfile of(
      LinearVelocity maxLinearVelocity,
      LinearAcceleration maxLinearAcceleration,
      AngularVelocity maxAngularVelocity,
      AngularAcceleration maxAngularAcceleration,
      Voltage nominalVoltage,
      Distance endTranslationTolerance,
      Angle endRotationTolerance,
      Distance intermediateHandoffRadius) {
    return new MotionProfile(
        Objects.requireNonNull(maxLinearVelocity, "maxLinearVelocity").in(Units.MetersPerSecond),
        Objects.requireNonNull(maxLinearAcceleration, "maxLinearAcceleration")
            .in(Units.MetersPerSecondPerSecond),
        Objects.requireNonNull(maxAngularVelocity, "maxAngularVelocity").in(Units.RadiansPerSecond),
        Objects.requireNonNull(maxAngularAcceleration, "maxAngularAcceleration")
            .in(Units.RadiansPerSecondPerSecond),
        Objects.requireNonNull(nominalVoltage, "nominalVoltage").in(Units.Volts),
        Objects.requireNonNull(endTranslationTolerance, "endTranslationTolerance").in(Units.Meters),
        Objects.requireNonNull(endRotationTolerance, "endRotationTolerance").in(Units.Radians),
        Objects.requireNonNull(intermediateHandoffRadius, "intermediateHandoffRadius")
            .in(Units.Meters));
  }

  /** Returns default maximum angular velocity in degrees per second. */
  public double maxAngularVelocityDegPerSec() {
    return Math.toDegrees(maxAngularVelocityRadPerSec);
  }

  /** Returns default maximum angular acceleration in degrees per second squared. */
  public double maxAngularAccelerationDegPerSec2() {
    return Math.toDegrees(maxAngularAccelerationRadPerSec2);
  }

  /** Returns final rotation completion tolerance in degrees. */
  public double endRotationToleranceDeg() {
    return Math.toDegrees(endRotationToleranceRad);
  }

  private static void requirePositiveFinite(double value, String name) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(name + " must be finite and > 0, got " + value);
    }
  }
}
