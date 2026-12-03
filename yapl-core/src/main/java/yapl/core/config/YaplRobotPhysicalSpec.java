// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import java.util.Objects;
import java.util.Set;

/**
 * Canonical, single-source physical robot specification used to synchronize external path generators ({@code
 * settings.json}) and external trajectory generators ({@code .chor}) configurations without unit or schema drift.
 *
 * @param holonomicMode true for holonomic swerve drivetrains, false for differential
 * @param robotMassKg total robot mass including battery and bumpers in kilograms
 * @param robotMoiKgM2 yaw moment of inertia about the robot center in kg*m^2
 * @param driveWheelRadiusMeters drive wheel radius in meters
 * @param driveGearing drive motor-to-wheel gear reduction (&gt; 0)
 * @param maxDriveSpeedMps maximum attainable linear drive speed in m/s
 * @param wheelCof tire-to-carpet coefficient of friction (&gt; 0)
 * @param driveMotorType exact external path generators drive motor enum string (e.g. {@code krakenX60})
 * @param driveCurrentLimitAmps drive motor stator current limit in amps
 * @param motorMaxAngularVelocityRadPerSec motor-shaft angular velocity limit for external trajectory generators {@code
 *     vmax} in rad/s (typically ~80% of free speed)
 * @param motorMaxTorqueNm motor-shaft peak torque limit for external trajectory generators {@code tmax} in N*m
 * @param flModuleX front-left module X offset from robot center in meters
 * @param flModuleY front-left module Y offset from robot center in meters
 * @param frModuleX front-right module X offset from robot center in meters
 * @param frModuleY front-right module Y offset from robot center in meters
 * @param blModuleX back-left module X offset from robot center in meters
 * @param blModuleY back-left module Y offset from robot center in meters
 * @param brModuleX back-right module X offset from robot center in meters
 * @param brModuleY back-right module Y offset from robot center in meters
 * @param robotLengthMeters full bumper-to-bumper length along X in meters
 * @param robotWidthMeters full bumper-to-bumper width along Y in meters
 * @param bumperOffsetXMeters bumper center X offset from robot origin in meters
 * @param bumperOffsetYMeters bumper center Y offset from robot origin in meters
 * @param defaultMaxAngVelDegPerSec default max angular velocity in deg/s (external path generators unit)
 * @param defaultMaxAngAccelDegPerSec2 default max angular acceleration in deg/s^2 (external path generators
 *     unit)
 */
public record YaplRobotPhysicalSpec(
    boolean holonomicMode,
    double robotMassKg,
    double robotMoiKgM2,
    double driveWheelRadiusMeters,
    double driveGearing,
    double maxDriveSpeedMps,
    double wheelCof,
    String driveMotorType,
    double driveCurrentLimitAmps,
    double motorMaxAngularVelocityRadPerSec,
    double motorMaxTorqueNm,
    double flModuleX,
    double flModuleY,
    double frModuleX,
    double frModuleY,
    double blModuleX,
    double blModuleY,
    double brModuleX,
    double brModuleY,
    double robotLengthMeters,
    double robotWidthMeters,
    double bumperOffsetXMeters,
    double bumperOffsetYMeters,
    double defaultMaxAngVelDegPerSec,
    double defaultMaxAngAccelDegPerSec2) {

  /** Exact external path generators {@code driveMotorType} enum strings. */
  public static final Set<String> VALID_PATHPLANNER_MOTORS =
      Set.of(
          "krakenX60",
          "krakenX60FOC",
          "falcon500",
          "falcon500FOC",
          "vortex",
          "NEO",
          "CIM",
          "miniCIM");

  private static final double SYMMETRY_TOLERANCE_METERS = 1e-6;

  public YaplRobotPhysicalSpec {
    requirePositiveFinite(robotMassKg, "robotMassKg");
    requirePositiveFinite(robotMoiKgM2, "robotMoiKgM2");
    requirePositiveFinite(driveWheelRadiusMeters, "driveWheelRadiusMeters");
    requirePositiveFinite(driveGearing, "driveGearing");
    requirePositiveFinite(maxDriveSpeedMps, "maxDriveSpeedMps");
    requirePositiveFinite(wheelCof, "wheelCof");
    Objects.requireNonNull(driveMotorType, "driveMotorType must not be null");
    if (!VALID_PATHPLANNER_MOTORS.contains(driveMotorType)) {
      throw new IllegalArgumentException(
          "Unsupported external path generators driveMotorType: "
              + driveMotorType
              + " (valid: "
              + VALID_PATHPLANNER_MOTORS
              + ")");
    }
    requirePositiveFinite(driveCurrentLimitAmps, "driveCurrentLimitAmps");
    requirePositiveFinite(motorMaxAngularVelocityRadPerSec, "motorMaxAngularVelocityRadPerSec");
    requirePositiveFinite(motorMaxTorqueNm, "motorMaxTorqueNm");
    requireFinite(flModuleX, "flModuleX");
    requireFinite(flModuleY, "flModuleY");
    requireFinite(frModuleX, "frModuleX");
    requireFinite(frModuleY, "frModuleY");
    requireFinite(blModuleX, "blModuleX");
    requireFinite(blModuleY, "blModuleY");
    requireFinite(brModuleX, "brModuleX");
    requireFinite(brModuleY, "brModuleY");
    requirePositiveFinite(robotLengthMeters, "robotLengthMeters");
    requirePositiveFinite(robotWidthMeters, "robotWidthMeters");
    requireFinite(bumperOffsetXMeters, "bumperOffsetXMeters");
    requireFinite(bumperOffsetYMeters, "bumperOffsetYMeters");
    requirePositiveFinite(defaultMaxAngVelDegPerSec, "defaultMaxAngVelDegPerSec");
    requirePositiveFinite(defaultMaxAngAccelDegPerSec2, "defaultMaxAngAccelDegPerSec2");
  }

  /**
   * Returns true if the four swerve modules are left-right symmetric about the robot X axis, as
   * required by external trajectory generators's {@code frontLeft}/{@code backLeft} module schema.
   *
   * @return true when front and back module pairs are symmetric within 1e-6 m
   */
  public boolean isLeftRightSymmetric() {
    return Math.abs(flModuleX - frModuleX) <= SYMMETRY_TOLERANCE_METERS
        && Math.abs(flModuleY + frModuleY) <= SYMMETRY_TOLERANCE_METERS
        && Math.abs(blModuleX - brModuleX) <= SYMMETRY_TOLERANCE_METERS
        && Math.abs(blModuleY + brModuleY) <= SYMMETRY_TOLERANCE_METERS;
  }

  /**
   * Returns external trajectory generators's front bumper half-dimension ({@code L/2 + bumperOffsetX}) in meters.
   *
   * @return front bumper distance from robot origin in meters
   */
  public double externalBumperFrontMeters() {
    return 0.5 * robotLengthMeters + bumperOffsetXMeters;
  }

  /**
   * Returns external trajectory generators's back bumper half-dimension ({@code L/2 - bumperOffsetX}) in meters.
   *
   * @return back bumper distance from robot origin in meters
   */
  public double externalBumperBackMeters() {
    return 0.5 * robotLengthMeters - bumperOffsetXMeters;
  }

  /**
   * Returns external trajectory generators's side bumper half-dimension ({@code W/2}) in meters.
   *
   * @return side bumper distance from robot origin in meters
   */
  public double externalBumperSideMeters() {
    return 0.5 * robotWidthMeters;
  }

  private static void requirePositiveFinite(double value, String name) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(name + " must be finite and > 0, got " + value);
    }
  }

  private static void requireFinite(double value, String name) {
    if (!Double.isFinite(value)) {
      throw new IllegalArgumentException(name + " must be finite, got " + value);
    }
  }
}
