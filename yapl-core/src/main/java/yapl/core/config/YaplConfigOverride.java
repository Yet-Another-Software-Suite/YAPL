// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import java.util.Objects;

/**
 * Immutable, composable modifier that overrides or scales specific fields of a base {@link
 * YaplUniversalConfig} before handing it to PathPlanner, BLine, Choreo, or YAPL (and before
 * verifying or auto-fixing that tool's GUI configuration files).
 *
 * <p>Example: run PathPlanner at 80% linear speed with tighter translation PID while keeping BLine
 * and Choreo on the base robot configuration:
 *
 * <pre>{@code
 * YaplConfigOverride conservativePathPlanner = YaplConfigOverride.builder()
 *     .scaleMaxLinearVelocity(0.80)
 *     .maxLinearAccelerationMps2(3.5)
 *     .translationPid(6.0, 0.0, 0.1)
 *     .build();
 * }</pre>
 */
public final class YaplConfigOverride {

  private static final YaplConfigOverride NONE = builder().build();

  private final Double maxLinearVelocityMps;
  private final Double maxLinearAccelerationMps2;
  private final Double maxAngularVelocityRadPerSec;
  private final Double maxAngularAccelerationRadPerSec2;
  private final Double nominalVoltage;
  private final Double endTranslationToleranceMeters;
  private final Double endRotationToleranceRad;
  private final Double intermediateHandoffRadiusMeters;
  private final double linearVelocityScale;
  private final double linearAccelerationScale;
  private final double angularVelocityScale;
  private final double angularAccelerationScale;
  private final YaplPidGains translationPid;
  private final YaplPidGains rotationPid;
  private final YaplPidGains crossTrackPid;
  private final Double robotMassKg;
  private final Double robotMoiKgM2;
  private final Double wheelCof;
  private final Double driveCurrentLimitAmps;
  private final Double maxDriveSpeedMps;
  private final Double robotLengthMeters;
  private final Double robotWidthMeters;
  private final Double bumperOffsetXMeters;
  private final Double bumperOffsetYMeters;
  private final YaplConfigOverride chainedNext;

  private YaplConfigOverride(Builder b, YaplConfigOverride chainedNext) {
    this.maxLinearVelocityMps = b.maxLinearVelocityMps;
    this.maxLinearAccelerationMps2 = b.maxLinearAccelerationMps2;
    this.maxAngularVelocityRadPerSec = b.maxAngularVelocityRadPerSec;
    this.maxAngularAccelerationRadPerSec2 = b.maxAngularAccelerationRadPerSec2;
    this.nominalVoltage = b.nominalVoltage;
    this.endTranslationToleranceMeters = b.endTranslationToleranceMeters;
    this.endRotationToleranceRad = b.endRotationToleranceRad;
    this.intermediateHandoffRadiusMeters = b.intermediateHandoffRadiusMeters;
    this.linearVelocityScale = b.linearVelocityScale;
    this.linearAccelerationScale = b.linearAccelerationScale;
    this.angularVelocityScale = b.angularVelocityScale;
    this.angularAccelerationScale = b.angularAccelerationScale;
    this.translationPid = b.translationPid;
    this.rotationPid = b.rotationPid;
    this.crossTrackPid = b.crossTrackPid;
    this.robotMassKg = b.robotMassKg;
    this.robotMoiKgM2 = b.robotMoiKgM2;
    this.wheelCof = b.wheelCof;
    this.driveCurrentLimitAmps = b.driveCurrentLimitAmps;
    this.maxDriveSpeedMps = b.maxDriveSpeedMps;
    this.robotLengthMeters = b.robotLengthMeters;
    this.robotWidthMeters = b.robotWidthMeters;
    this.bumperOffsetXMeters = b.bumperOffsetXMeters;
    this.bumperOffsetYMeters = b.bumperOffsetYMeters;
    this.chainedNext = chainedNext;
  }

  private YaplConfigOverride(YaplConfigOverride first, YaplConfigOverride next) {
    this.maxLinearVelocityMps = first.maxLinearVelocityMps;
    this.maxLinearAccelerationMps2 = first.maxLinearAccelerationMps2;
    this.maxAngularVelocityRadPerSec = first.maxAngularVelocityRadPerSec;
    this.maxAngularAccelerationRadPerSec2 = first.maxAngularAccelerationRadPerSec2;
    this.nominalVoltage = first.nominalVoltage;
    this.endTranslationToleranceMeters = first.endTranslationToleranceMeters;
    this.endRotationToleranceRad = first.endRotationToleranceRad;
    this.intermediateHandoffRadiusMeters = first.intermediateHandoffRadiusMeters;
    this.linearVelocityScale = first.linearVelocityScale;
    this.linearAccelerationScale = first.linearAccelerationScale;
    this.angularVelocityScale = first.angularVelocityScale;
    this.angularAccelerationScale = first.angularAccelerationScale;
    this.translationPid = first.translationPid;
    this.rotationPid = first.rotationPid;
    this.crossTrackPid = first.crossTrackPid;
    this.robotMassKg = first.robotMassKg;
    this.robotMoiKgM2 = first.robotMoiKgM2;
    this.wheelCof = first.wheelCof;
    this.driveCurrentLimitAmps = first.driveCurrentLimitAmps;
    this.maxDriveSpeedMps = first.maxDriveSpeedMps;
    this.robotLengthMeters = first.robotLengthMeters;
    this.robotWidthMeters = first.robotWidthMeters;
    this.bumperOffsetXMeters = first.bumperOffsetXMeters;
    this.bumperOffsetYMeters = first.bumperOffsetYMeters;
    this.chainedNext = first.chainedNext == null ? next : first.chainedNext.andThen(next);
  }

  /** Returns a no-op override that leaves the base configuration unchanged. */
  public static YaplConfigOverride none() {
    return NONE;
  }

  /** Returns a new {@link Builder} for constructing a target-specific override modifier. */
  public static Builder builder() {
    return new Builder();
  }

  /**
   * Composes this override with {@code next}, applying {@code this} first and then {@code next}.
   */
  public YaplConfigOverride andThen(YaplConfigOverride next) {
    Objects.requireNonNull(next, "next must not be null");
    if (this == NONE) {
      return next;
    }
    if (next == NONE) {
      return this;
    }
    return new YaplConfigOverride(this, next);
  }

  /** Applies this override (and any chained overrides) to {@code base}. */
  public YaplLibraryConfig apply(YaplLibraryConfig base) {
    Objects.requireNonNull(base, "base must not be null");
    YaplMotionProfile m = base.motionProfile();
    double linVel =
        (maxLinearVelocityMps != null ? maxLinearVelocityMps : m.maxLinearVelocityMps())
            * linearVelocityScale;
    double linAcc =
        (maxLinearAccelerationMps2 != null
                ? maxLinearAccelerationMps2
                : m.maxLinearAccelerationMps2())
            * linearAccelerationScale;
    double angVel =
        (maxAngularVelocityRadPerSec != null
                ? maxAngularVelocityRadPerSec
                : m.maxAngularVelocityRadPerSec())
            * angularVelocityScale;
    double angAcc =
        (maxAngularAccelerationRadPerSec2 != null
                ? maxAngularAccelerationRadPerSec2
                : m.maxAngularAccelerationRadPerSec2())
            * angularAccelerationScale;
    double voltage = nominalVoltage != null ? nominalVoltage : m.nominalVoltage();
    double endTrans =
        endTranslationToleranceMeters != null
            ? endTranslationToleranceMeters
            : m.endTranslationToleranceMeters();
    double endRot =
        endRotationToleranceRad != null ? endRotationToleranceRad : m.endRotationToleranceRad();
    double handoff =
        intermediateHandoffRadiusMeters != null
            ? intermediateHandoffRadiusMeters
            : m.intermediateHandoffRadiusMeters();

    YaplMotionProfile newMotion =
        new YaplMotionProfile(linVel, linAcc, angVel, angAcc, voltage, endTrans, endRot, handoff);

    YaplRobotPhysicalSpec p = base.physicalSpec();
    YaplRobotPhysicalSpec newPhys =
        new YaplRobotPhysicalSpec(
            p.holonomicMode(),
            robotMassKg != null ? robotMassKg : p.robotMassKg(),
            robotMoiKgM2 != null ? robotMoiKgM2 : p.robotMoiKgM2(),
            p.driveWheelRadiusMeters(),
            p.driveGearing(),
            maxDriveSpeedMps != null ? maxDriveSpeedMps : p.maxDriveSpeedMps(),
            wheelCof != null ? wheelCof : p.wheelCof(),
            p.driveMotorType(),
            driveCurrentLimitAmps != null ? driveCurrentLimitAmps : p.driveCurrentLimitAmps(),
            p.motorMaxAngularVelocityRadPerSec(),
            p.motorMaxTorqueNm(),
            p.flModuleX(),
            p.flModuleY(),
            p.frModuleX(),
            p.frModuleY(),
            p.blModuleX(),
            p.blModuleY(),
            p.brModuleX(),
            p.brModuleY(),
            robotLengthMeters != null ? robotLengthMeters : p.robotLengthMeters(),
            robotWidthMeters != null ? robotWidthMeters : p.robotWidthMeters(),
            bumperOffsetXMeters != null ? bumperOffsetXMeters : p.bumperOffsetXMeters(),
            bumperOffsetYMeters != null ? bumperOffsetYMeters : p.bumperOffsetYMeters(),
            newMotion.maxAngularVelocityDegPerSec(),
            newMotion.maxAngularAccelerationDegPerSec2());

    YaplLibraryConfig result =
        new YaplLibraryConfig(
            base.target(),
            newPhys,
            newMotion,
            translationPid != null ? translationPid : base.translationPid(),
            rotationPid != null ? rotationPid : base.rotationPid(),
            crossTrackPid != null ? crossTrackPid : base.crossTrackPid());

    return chainedNext != null ? chainedNext.apply(result) : result;
  }

  /** Fluent builder for {@link YaplConfigOverride}. */
  public static final class Builder {
    private Double maxLinearVelocityMps;
    private Double maxLinearAccelerationMps2;
    private Double maxAngularVelocityRadPerSec;
    private Double maxAngularAccelerationRadPerSec2;
    private Double nominalVoltage;
    private Double endTranslationToleranceMeters;
    private Double endRotationToleranceRad;
    private Double intermediateHandoffRadiusMeters;
    private double linearVelocityScale = 1.0;
    private double linearAccelerationScale = 1.0;
    private double angularVelocityScale = 1.0;
    private double angularAccelerationScale = 1.0;
    private YaplPidGains translationPid;
    private YaplPidGains rotationPid;
    private YaplPidGains crossTrackPid;
    private Double robotMassKg;
    private Double robotMoiKgM2;
    private Double wheelCof;
    private Double driveCurrentLimitAmps;
    private Double maxDriveSpeedMps;
    private Double robotLengthMeters;
    private Double robotWidthMeters;
    private Double bumperOffsetXMeters;
    private Double bumperOffsetYMeters;

    private Builder() {}

    public Builder maxLinearVelocityMps(double value) {
      this.maxLinearVelocityMps = requirePositive(value, "maxLinearVelocityMps");
      return this;
    }

    public Builder maxLinearAccelerationMps2(double value) {
      this.maxLinearAccelerationMps2 = requirePositive(value, "maxLinearAccelerationMps2");
      return this;
    }

    public Builder maxAngularVelocityRadPerSec(double value) {
      this.maxAngularVelocityRadPerSec = requirePositive(value, "maxAngularVelocityRadPerSec");
      return this;
    }

    public Builder maxAngularVelocityDegPerSec(double degPerSec) {
      return maxAngularVelocityRadPerSec(Math.toRadians(requirePositive(degPerSec, "degPerSec")));
    }

    public Builder maxAngularAccelerationRadPerSec2(double value) {
      this.maxAngularAccelerationRadPerSec2 =
          requirePositive(value, "maxAngularAccelerationRadPerSec2");
      return this;
    }

    public Builder maxAngularAccelerationDegPerSec2(double degPerSec2) {
      return maxAngularAccelerationRadPerSec2(
          Math.toRadians(requirePositive(degPerSec2, "degPerSec2")));
    }

    public Builder nominalVoltage(double value) {
      this.nominalVoltage = requirePositive(value, "nominalVoltage");
      return this;
    }

    public Builder endTranslationToleranceMeters(double value) {
      this.endTranslationToleranceMeters = requirePositive(value, "endTranslationToleranceMeters");
      return this;
    }

    public Builder endRotationToleranceRad(double value) {
      this.endRotationToleranceRad = requirePositive(value, "endRotationToleranceRad");
      return this;
    }

    public Builder endRotationToleranceDeg(double deg) {
      return endRotationToleranceRad(Math.toRadians(requirePositive(deg, "deg")));
    }

    public Builder intermediateHandoffRadiusMeters(double value) {
      this.intermediateHandoffRadiusMeters =
          requirePositive(value, "intermediateHandoffRadiusMeters");
      return this;
    }

    /** Multiplies the effective max linear velocity by {@code factor} (&gt; 0). */
    public Builder scaleMaxLinearVelocity(double factor) {
      this.linearVelocityScale *= requirePositive(factor, "linearVelocityScale");
      return this;
    }

    /** Multiplies the effective max linear acceleration by {@code factor} (&gt; 0). */
    public Builder scaleMaxLinearAcceleration(double factor) {
      this.linearAccelerationScale *= requirePositive(factor, "linearAccelerationScale");
      return this;
    }

    /** Multiplies the effective max angular velocity by {@code factor} (&gt; 0). */
    public Builder scaleMaxAngularVelocity(double factor) {
      this.angularVelocityScale *= requirePositive(factor, "angularVelocityScale");
      return this;
    }

    /** Multiplies the effective max angular acceleration by {@code factor} (&gt; 0). */
    public Builder scaleMaxAngularAcceleration(double factor) {
      this.angularAccelerationScale *= requirePositive(factor, "angularAccelerationScale");
      return this;
    }

    public Builder translationPid(YaplPidGains gains) {
      this.translationPid = Objects.requireNonNull(gains, "gains must not be null");
      return this;
    }

    public Builder translationPid(double kP, double kI, double kD) {
      return translationPid(new YaplPidGains(kP, kI, kD));
    }

    public Builder rotationPid(YaplPidGains gains) {
      this.rotationPid = Objects.requireNonNull(gains, "gains must not be null");
      return this;
    }

    public Builder rotationPid(double kP, double kI, double kD) {
      return rotationPid(new YaplPidGains(kP, kI, kD));
    }

    public Builder crossTrackPid(YaplPidGains gains) {
      this.crossTrackPid = Objects.requireNonNull(gains, "gains must not be null");
      return this;
    }

    public Builder crossTrackPid(double kP, double kI, double kD) {
      return crossTrackPid(new YaplPidGains(kP, kI, kD));
    }

    public Builder robotMassKg(double value) {
      this.robotMassKg = requirePositive(value, "robotMassKg");
      return this;
    }

    public Builder robotMoiKgM2(double value) {
      this.robotMoiKgM2 = requirePositive(value, "robotMoiKgM2");
      return this;
    }

    public Builder wheelCof(double value) {
      this.wheelCof = requirePositive(value, "wheelCof");
      return this;
    }

    public Builder driveCurrentLimitAmps(double value) {
      this.driveCurrentLimitAmps = requirePositive(value, "driveCurrentLimitAmps");
      return this;
    }

    public Builder maxDriveSpeedMps(double value) {
      this.maxDriveSpeedMps = requirePositive(value, "maxDriveSpeedMps");
      return this;
    }

    public Builder bumperSizeMeters(double lengthMeters, double widthMeters) {
      this.robotLengthMeters = requirePositive(lengthMeters, "lengthMeters");
      this.robotWidthMeters = requirePositive(widthMeters, "widthMeters");
      return this;
    }

    public Builder bumperOffsetMeters(double xMeters, double yMeters) {
      if (!Double.isFinite(xMeters) || !Double.isFinite(yMeters)) {
        throw new IllegalArgumentException("bumperOffsetMeters must be finite");
      }
      this.bumperOffsetXMeters = xMeters;
      this.bumperOffsetYMeters = yMeters;
      return this;
    }

    public YaplConfigOverride build() {
      return new YaplConfigOverride(this, null);
    }

    private static double requirePositive(double value, String name) {
      if (!Double.isFinite(value) || value <= 0.0) {
        throw new IllegalArgumentException(name + " must be finite and > 0, got " + value);
      }
      return value;
    }
  }
}
