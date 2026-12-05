// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RadiansPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;

import java.util.Objects;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Time;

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

  /** Creates {@link MotionConstraints} using unit-safe WPILib 2027 {@code Measure} types. */
  public static MotionConstraints of(
      LinearVelocity maxLinearVelocity,
      LinearAcceleration maxLinearAcceleration,
      AngularVelocity maxAngularVelocity,
      AngularAcceleration maxAngularAcceleration,
      Distance positionTolerance,
      Angle headingTolerance,
      Distance terminalHandoffRadius,
      Time stallTimeout) {
    Objects.requireNonNull(maxLinearVelocity, "maxLinearVelocity must not be null");
    Objects.requireNonNull(maxLinearAcceleration, "maxLinearAcceleration must not be null");
    Objects.requireNonNull(maxAngularVelocity, "maxAngularVelocity must not be null");
    Objects.requireNonNull(maxAngularAcceleration, "maxAngularAcceleration must not be null");
    Objects.requireNonNull(positionTolerance, "positionTolerance must not be null");
    Objects.requireNonNull(headingTolerance, "headingTolerance must not be null");
    Objects.requireNonNull(terminalHandoffRadius, "terminalHandoffRadius must not be null");
    Objects.requireNonNull(stallTimeout, "stallTimeout must not be null");
    return new MotionConstraints(
        maxLinearVelocity.in(MetersPerSecond),
        maxLinearAcceleration.in(MetersPerSecondPerSecond),
        maxAngularVelocity.in(RadiansPerSecond),
        maxAngularAcceleration.in(RadiansPerSecondPerSecond),
        positionTolerance.in(Meters),
        headingTolerance.in(Radians),
        terminalHandoffRadius.in(Meters),
        stallTimeout.in(Seconds));
  }

  /** Starts a fluent builder initialized with {@link #defaultSwerve()} values. */
  public static Builder builder() {
    return new Builder();
  }

  /** Fluent builder for {@link MotionConstraints} with WPILib {@code Measure} setters. */
  public static final class Builder {
    private double maxLinearMps = 4.5;
    private double maxLinearAccelMps2 = 6.0;
    private double maxAngularRadPerSec = Math.toRadians(360.0);
    private double maxAngularAccelRadPerSec2 = Math.toRadians(720.0);
    private double positionToleranceMeters = 0.04;
    private double headingToleranceRad = Math.toRadians(2.5);
    private double terminalHandoffRadiusMeters = 1.0;
    private double stallTimeoutSeconds = 5.0;

    private Builder() {}

    public Builder maxLinearVelocity(LinearVelocity velocity) {
      this.maxLinearMps = Objects.requireNonNull(velocity, "velocity").in(MetersPerSecond);
      return this;
    }

    public Builder maxLinearAcceleration(LinearAcceleration acceleration) {
      this.maxLinearAccelMps2 =
          Objects.requireNonNull(acceleration, "acceleration").in(MetersPerSecondPerSecond);
      return this;
    }

    public Builder maxAngularVelocity(AngularVelocity velocity) {
      this.maxAngularRadPerSec = Objects.requireNonNull(velocity, "velocity").in(RadiansPerSecond);
      return this;
    }

    public Builder maxAngularAcceleration(AngularAcceleration acceleration) {
      this.maxAngularAccelRadPerSec2 =
          Objects.requireNonNull(acceleration, "acceleration").in(RadiansPerSecondPerSecond);
      return this;
    }

    public Builder positionTolerance(Distance tolerance) {
      this.positionToleranceMeters = Objects.requireNonNull(tolerance, "tolerance").in(Meters);
      return this;
    }

    public Builder headingTolerance(Angle tolerance) {
      this.headingToleranceRad = Objects.requireNonNull(tolerance, "tolerance").in(Radians);
      return this;
    }

    public Builder terminalHandoffRadius(Distance radius) {
      this.terminalHandoffRadiusMeters = Objects.requireNonNull(radius, "radius").in(Meters);
      return this;
    }

    public Builder stallTimeout(Time timeout) {
      this.stallTimeoutSeconds = Objects.requireNonNull(timeout, "timeout").in(Seconds);
      return this;
    }

    public MotionConstraints build() {
      return new MotionConstraints(
          maxLinearMps,
          maxLinearAccelMps2,
          maxAngularRadPerSec,
          maxAngularAccelRadPerSec2,
          positionToleranceMeters,
          headingToleranceRad,
          terminalHandoffRadiusMeters,
          stallTimeoutSeconds);
    }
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
