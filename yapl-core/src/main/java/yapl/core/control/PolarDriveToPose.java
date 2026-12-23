// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.control;

import java.util.OptionalDouble;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.MotionConstraints;

/**
 * 6328/4146-inspired polar close-in aligner with continuous convergence hold timer and slew-rate
 * linear/angular acceleration limiting.
 */
public final class PolarDriveToPose {
  private static final double MIN_DIST_METERS = 1e-6;

  private final double distanceKp;
  private final double headingKp;
  private final double convergenceHoldSeconds;
  private double withinToleranceSeconds;
  private double prevVxMps;
  private double prevVyMps;
  private double prevOmegaRadPerSec;
  private boolean hasPrevOutput;

  public PolarDriveToPose(double distanceKp, double headingKp, double convergenceHoldSeconds) {
    this.distanceKp = distanceKp;
    this.headingKp = headingKp;
    this.convergenceHoldSeconds = Math.max(0.0, convergenceHoldSeconds);
  }

  public static PolarDriveToPose defaultSwerve() {
    return new PolarDriveToPose(3.5, 6.0, 0.10);
  }

  public void reset() {
    withinToleranceSeconds = 0.0;
    prevVxMps = 0.0;
    prevVyMps = 0.0;
    prevOmegaRadPerSec = 0.0;
    hasPrevOutput = false;
  }

  /** Seeds the slew-rate limiter with current chassis speeds for smooth handoff transitions. */
  public void seedVelocity(ChassisVelocities currentSpeeds) {
    if (currentSpeeds != null) {
      prevVxMps = Double.isFinite(currentSpeeds.vx) ? currentSpeeds.vx : 0.0;
      prevVyMps = Double.isFinite(currentSpeeds.vy) ? currentSpeeds.vy : 0.0;
      prevOmegaRadPerSec = Double.isFinite(currentSpeeds.omega) ? currentSpeeds.omega : 0.0;
      hasPrevOutput = true;
    }
  }

  public ChassisVelocities calculate(
      Pose2d currentPose,
      Pose2d goalPose,
      MotionConstraints constraints,
      double dtSeconds,
      Supplier<OptionalDouble> rotationOverrideRadPerSec) {
    Translation2d error = goalPose.getTranslation().minus(currentPose.getTranslation());
    double dist = error.getNorm();
    double headingErr = goalPose.getRotation().minus(currentPose.getRotation()).getRadians();

    OptionalDouble override =
        rotationOverrideRadPerSec != null
            ? rotationOverrideRadPerSec.get()
            : OptionalDouble.empty();
    boolean hasRotationOverride = override.isPresent() && Double.isFinite(override.getAsDouble());

    boolean inTol =
        dist <= constraints.positionToleranceMeters()
            && (hasRotationOverride || Math.abs(headingErr) <= constraints.headingToleranceRad());
    if (inTol) {
      withinToleranceSeconds += Math.max(0.0, dtSeconds);
    } else {
      withinToleranceSeconds = 0.0;
    }

    // The proportional term alone brakes too late from speed; also cap the speed so the robot
    // can stop at the goal with its acceleration limit.
    double speed =
        Math.min(
            Math.min(constraints.maxLinearMps(), dist * distanceKp),
            PathSpeedLimits.brakingSpeed(
                0.0,
                dist,
                constraints.maxLinearAccelMps2() * PathSpeedLimits.BRAKING_ACCEL_FRACTION));
    double targetVx = dist > MIN_DIST_METERS ? (error.getX() / dist) * speed : 0.0;
    double targetVy = dist > MIN_DIST_METERS ? (error.getY() / dist) * speed : 0.0;

    double targetOmega;
    if (hasRotationOverride) {
      targetOmega =
          Math.clamp(
              override.getAsDouble(),
              -constraints.maxAngularRadPerSec(),
              constraints.maxAngularRadPerSec());
    } else {
      targetOmega =
          Math.clamp(
              headingErr * headingKp,
              -constraints.maxAngularRadPerSec(),
              constraints.maxAngularRadPerSec());
    }

    double vx = targetVx;
    double vy = targetVy;
    double omega = targetOmega;

    if (Double.isFinite(dtSeconds) && dtSeconds > 0.0) {
      double baseVx = hasPrevOutput ? prevVxMps : 0.0;
      double baseVy = hasPrevOutput ? prevVyMps : 0.0;
      double baseOmega = hasPrevOutput ? prevOmegaRadPerSec : 0.0;

      double maxLinearDelta = constraints.maxLinearAccelMps2() * dtSeconds;
      double dvx = targetVx - baseVx;
      double dvy = targetVy - baseVy;
      double dvNorm = Math.hypot(dvx, dvy);
      if (dvNorm > maxLinearDelta && dvNorm > MIN_DIST_METERS) {
        double scale = maxLinearDelta / dvNorm;
        vx = baseVx + dvx * scale;
        vy = baseVy + dvy * scale;
      }

      double maxAngularDelta = constraints.maxAngularAccelRadPerSec2() * dtSeconds;
      double dOmega = Math.clamp(targetOmega - baseOmega, -maxAngularDelta, maxAngularDelta);
      omega = baseOmega + dOmega;
    }

    prevVxMps = vx;
    prevVyMps = vy;
    prevOmegaRadPerSec = omega;
    hasPrevOutput = true;

    return new ChassisVelocities(vx, vy, omega);
  }

  public boolean isArrived() {
    return withinToleranceSeconds >= convergenceHoldSeconds;
  }
}
