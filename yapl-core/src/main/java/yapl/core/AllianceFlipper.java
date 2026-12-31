// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import java.util.Objects;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Distance;

/**
 * Symmetric field-coordinate alliance flipper supporting 180-degree rotational, X-mirror, and
 * Y-mirror symmetry.
 *
 * <p>Poses are in {@link FieldCoordinateSystem#CENTER_RED} unless another system is passed to the
 * constructor. In that system the result does not depend on the field dimensions.
 */
public final class AllianceFlipper {
  public enum FlipMode {
    NONE,
    ROTATIONAL_180,
    MIRROR_X,
    MIRROR_Y
  }

  private final double fieldLengthMeters;
  private final double fieldWidthMeters;
  private final FlipMode mode;
  private final FieldCoordinateSystem coordinateSystem;

  /** Creates a flipper for {@link FieldCoordinateSystem#CENTER_RED} poses. */
  public AllianceFlipper(double fieldLengthMeters, double fieldWidthMeters, FlipMode mode) {
    this(fieldLengthMeters, fieldWidthMeters, mode, FieldCoordinateSystem.CENTER_RED);
  }

  /** Creates a flipper for poses in the given {@link FieldCoordinateSystem}. */
  public AllianceFlipper(
      double fieldLengthMeters,
      double fieldWidthMeters,
      FlipMode mode,
      FieldCoordinateSystem coordinateSystem) {
    if (!Double.isFinite(fieldLengthMeters) || fieldLengthMeters <= 0.0) {
      throw new IllegalArgumentException("fieldLengthMeters must be positive");
    }
    if (!Double.isFinite(fieldWidthMeters) || fieldWidthMeters <= 0.0) {
      throw new IllegalArgumentException("fieldWidthMeters must be positive");
    }
    this.fieldLengthMeters = fieldLengthMeters;
    this.fieldWidthMeters = fieldWidthMeters;
    this.mode = Objects.requireNonNull(mode, "mode must not be null");
    this.coordinateSystem =
        Objects.requireNonNull(coordinateSystem, "coordinateSystem must not be null");
  }

  /**
   * Creates a flipper for {@link FieldCoordinateSystem#CENTER_RED} poses using strongly typed
   * WPILib {@link Distance} dimensions.
   */
  public AllianceFlipper(Distance fieldLength, Distance fieldWidth, FlipMode mode) {
    this(fieldLength, fieldWidth, mode, FieldCoordinateSystem.CENTER_RED);
  }

  /**
   * Creates a flipper for poses in the given {@link FieldCoordinateSystem} using strongly typed
   * WPILib {@link Distance} dimensions.
   */
  public AllianceFlipper(
      Distance fieldLength,
      Distance fieldWidth,
      FlipMode mode,
      FieldCoordinateSystem coordinateSystem) {
    this(
        Objects.requireNonNull(fieldLength, "fieldLength must not be null").in(Units.Meters),
        Objects.requireNonNull(fieldWidth, "fieldWidth must not be null").in(Units.Meters),
        mode,
        coordinateSystem);
  }

  /** Returns the field length as a WPILib {@link Distance}. */
  public Distance fieldLength() {
    return Units.Meters.of(fieldLengthMeters);
  }

  /** Returns the field width as a WPILib {@link Distance}. */
  public Distance fieldWidth() {
    return Units.Meters.of(fieldWidthMeters);
  }

  public Translation2d flip(Translation2d point) {
    Objects.requireNonNull(point, "point must not be null");
    return switch (mode) {
      case NONE -> point;
      case ROTATIONAL_180 -> new Translation2d(oppositeX(point), oppositeY(point));
      case MIRROR_X -> new Translation2d(oppositeX(point), point.getY());
      case MIRROR_Y -> new Translation2d(point.getX(), oppositeY(point));
    };
  }

  /** Reflects X about the field center, which is at the midpoint of the X bounds. */
  private double oppositeX(Translation2d point) {
    return 2.0 * coordinateSystem.minX(fieldLengthMeters) + fieldLengthMeters - point.getX();
  }

  /** Reflects Y about the field center, which is at the midpoint of the Y bounds. */
  private double oppositeY(Translation2d point) {
    return 2.0 * coordinateSystem.minY(fieldWidthMeters) + fieldWidthMeters - point.getY();
  }

  public Rotation2d flip(Rotation2d heading) {
    Objects.requireNonNull(heading, "heading must not be null");
    return switch (mode) {
      case NONE -> heading;
      case ROTATIONAL_180 -> heading.plus(Rotation2d.fromRadians(Math.PI));
      case MIRROR_X -> new Rotation2d(-heading.getCos(), heading.getSin());
      case MIRROR_Y -> new Rotation2d(heading.getCos(), -heading.getSin());
    };
  }

  public Pose2d flip(Pose2d pose) {
    Objects.requireNonNull(pose, "pose must not be null");
    return new Pose2d(flip(pose.getTranslation()), flip(pose.getRotation()));
  }

  /** Flips field-relative velocities. */
  public ChassisVelocities flip(ChassisVelocities velocities) {
    Objects.requireNonNull(velocities, "velocities must not be null");
    return switch (mode) {
      case NONE -> velocities;
      case ROTATIONAL_180 ->
          new ChassisVelocities(-velocities.vx, -velocities.vy, velocities.omega);
      case MIRROR_X -> new ChassisVelocities(-velocities.vx, velocities.vy, -velocities.omega);
      case MIRROR_Y -> new ChassisVelocities(velocities.vx, -velocities.vy, -velocities.omega);
    };
  }

  /** Flips field-relative accelerations. */
  public ChassisAccelerations flip(ChassisAccelerations accelerations) {
    Objects.requireNonNull(accelerations, "accelerations must not be null");
    ChassisVelocities flipped =
        flip(new ChassisVelocities(accelerations.ax, accelerations.ay, accelerations.alpha));
    return new ChassisAccelerations(flipped.vx, flipped.vy, flipped.omega);
  }

  public double getFieldLengthMeters() {
    return fieldLengthMeters;
  }

  public double getFieldWidthMeters() {
    return fieldWidthMeters;
  }

  public FlipMode getMode() {
    return mode;
  }

  /** Returns the coordinate system of the poses this flipper accepts and returns. */
  public FieldCoordinateSystem getCoordinateSystem() {
    return coordinateSystem;
  }
}
