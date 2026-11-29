// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.control;

import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Orbit 1690-inspired 3-axis coupled swerve acceleration limiter combining:
 *
 * <ul>
 *   <li>Motor back-EMF forward acceleration taper {@code a_max * (1 - v / v_max)},
 *   <li>CG tilt-over acceleration cap {@code g * min(L / (2*h), W / (2*h)) * safetyFactor}, and
 *   <li>Circular carpet friction-skid limit {@code mu * g}.
 * </ul>
 *
 * <p>Also provides an X-lock defense planting gate to zero translation under heavy defense.
 */
public final class CoupledSwerveAccelLimiter {
  public static final double GRAVITY_MPS2 = 9.80665;
  private static final double MIN_NORM = 1e-6;

  public record Config(
      double maxSpeedMps,
      double maxMotorAccelMps2,
      double maxBrakeDecelMps2,
      double wheelbaseMeters,
      double trackwidthMeters,
      double cgHeightMeters,
      double tiltSafetyFactor,
      double carpetFrictionMu) {
    public Config {
      if (!Double.isFinite(maxSpeedMps) || maxSpeedMps <= 0.0) {
        throw new IllegalArgumentException("maxSpeedMps must be positive");
      }
      if (!Double.isFinite(maxMotorAccelMps2) || maxMotorAccelMps2 <= 0.0) {
        throw new IllegalArgumentException("maxMotorAccelMps2 must be positive");
      }
      if (!Double.isFinite(maxBrakeDecelMps2) || maxBrakeDecelMps2 <= 0.0) {
        throw new IllegalArgumentException("maxBrakeDecelMps2 must be positive");
      }
      if (!Double.isFinite(wheelbaseMeters) || wheelbaseMeters <= 0.0) {
        throw new IllegalArgumentException("wheelbaseMeters must be positive");
      }
      if (!Double.isFinite(trackwidthMeters) || trackwidthMeters <= 0.0) {
        throw new IllegalArgumentException("trackwidthMeters must be positive");
      }
      if (!Double.isFinite(cgHeightMeters) || cgHeightMeters <= 0.0) {
        throw new IllegalArgumentException("cgHeightMeters must be positive");
      }
      if (!Double.isFinite(tiltSafetyFactor) || tiltSafetyFactor <= 0.0 || tiltSafetyFactor > 1.0) {
        throw new IllegalArgumentException("tiltSafetyFactor must be in (0, 1]");
      }
      if (!Double.isFinite(carpetFrictionMu) || carpetFrictionMu <= 0.0) {
        throw new IllegalArgumentException("carpetFrictionMu must be positive");
      }
    }

    public static Config defaultSwerve() {
      return new Config(4.8, 12.0, 14.0, 0.62, 0.62, 0.35, 0.85, 1.15);
    }
  }

  private static final double DEFAULT_MAX_ANGULAR_ACCEL_RAD_PER_SEC2 = 20.0;

  private final Config config;
  private final double maxAngularAccelRadPerSec2;
  private double prevVxMps;
  private double prevVyMps;
  private double prevOmegaRadPerSec;
  private boolean xLockDefenseActive;

  public CoupledSwerveAccelLimiter(Config config) {
    this(config, DEFAULT_MAX_ANGULAR_ACCEL_RAD_PER_SEC2);
  }

  public CoupledSwerveAccelLimiter(Config config, double maxAngularAccelRadPerSec2) {
    if (config == null) {
      throw new IllegalArgumentException("config must not be null");
    }
    if (!Double.isFinite(maxAngularAccelRadPerSec2) || maxAngularAccelRadPerSec2 <= 0.0) {
      throw new IllegalArgumentException("maxAngularAccelRadPerSec2 must be positive");
    }
    this.config = config;
    this.maxAngularAccelRadPerSec2 = maxAngularAccelRadPerSec2;
  }

  public void reset(double vxMps, double vyMps) {
    reset(vxMps, vyMps, 0.0);
  }

  public void reset(double vxMps, double vyMps, double omegaRadPerSec) {
    prevVxMps = Double.isFinite(vxMps) ? vxMps : 0.0;
    prevVyMps = Double.isFinite(vyMps) ? vyMps : 0.0;
    prevOmegaRadPerSec = Double.isFinite(omegaRadPerSec) ? omegaRadPerSec : 0.0;
    xLockDefenseActive = false;
  }

  public void setXLockDefenseActive(boolean active) {
    this.xLockDefenseActive = active;
  }

  public boolean isXLockDefenseActive() {
    return xLockDefenseActive;
  }

  /** Computes the CG tilt-over acceleration limit in m/s^2. */
  public double maxTiltAccelMps2() {
    double halfSpan = 0.5 * Math.min(config.wheelbaseMeters(), config.trackwidthMeters());
    return GRAVITY_MPS2 * (halfSpan / config.cgHeightMeters()) * config.tiltSafetyFactor();
  }

  /** Computes the carpet friction-circle acceleration limit in m/s^2. */
  public double maxSkidAccelMps2() {
    return config.carpetFrictionMu() * GRAVITY_MPS2;
  }

  /** Computes the back-EMF motor forward acceleration available at {@code currentSpeedMps}. */
  public double maxMotorForwardAccelMps2(double currentSpeedMps) {
    double ratio = Math.clamp(Math.abs(currentSpeedMps) / config.maxSpeedMps(), 0.0, 1.0);
    return config.maxMotorAccelMps2() * Math.max(0.05, 1.0 - ratio);
  }

  /** Limits desired chassis velocities across motor, CG tilt, and carpet friction limits. */
  public ChassisVelocities limit(ChassisVelocities desired, double dtSeconds) {
    if (desired == null) {
      return new ChassisVelocities(0.0, 0.0, 0.0);
    }
    double omega = Double.isFinite(desired.omega) ? desired.omega : 0.0;
    if (xLockDefenseActive) {
      prevVxMps = 0.0;
      prevVyMps = 0.0;
      prevOmegaRadPerSec = 0.0;
      return new ChassisVelocities(0.0, 0.0, 0.0);
    }
    double targetVx = Double.isFinite(desired.vx) ? desired.vx : 0.0;
    double targetVy = Double.isFinite(desired.vy) ? desired.vy : 0.0;
    if (!Double.isFinite(dtSeconds) || dtSeconds <= 0.0) {
      return new ChassisVelocities(prevVxMps, prevVyMps, prevOmegaRadPerSec);
    }

    double dvx = targetVx - prevVxMps;
    double dvy = targetVy - prevVyMps;
    double dvNorm = Math.hypot(dvx, dvy);
    double curSpeed = Math.hypot(prevVxMps, prevVyMps);

    double physicalCap = Math.min(maxTiltAccelMps2(), maxSkidAccelMps2());
    // Only grant braking authority when dv opposes current motion (dv . v < 0);
    // constant-speed turns (dv . v == 0) remain bounded by motor/lateral traction.
    double dot = dvx * prevVxMps + dvy * prevVyMps;
    boolean isBraking = curSpeed > MIN_NORM && dot < -MIN_NORM * curSpeed;
    double driveCap =
        isBraking ? config.maxBrakeDecelMps2() : maxMotorForwardAccelMps2(curSpeed);
    double allowedAccel = Math.min(physicalCap, driveCap);
    double maxDelta = allowedAccel * dtSeconds;

    if (dvNorm > maxDelta && dvNorm > MIN_NORM) {
      double scale = maxDelta / dvNorm;
      prevVxMps += dvx * scale;
      prevVyMps += dvy * scale;
    } else {
      prevVxMps = targetVx;
      prevVyMps = targetVy;
    }

    double maxOmegaDelta = maxAngularAccelRadPerSec2 * dtSeconds;
    prevOmegaRadPerSec += Math.clamp(omega - prevOmegaRadPerSec, -maxOmegaDelta, maxOmegaDelta);
    return new ChassisVelocities(prevVxMps, prevVyMps, prevOmegaRadPerSec);
  }
}
