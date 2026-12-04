// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import java.util.Objects;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Distance;

/**
 * Symmetric field-coordinate alliance flipper supporting 180-degree rotational, X-mirror, and
 * Y-mirror symmetry.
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

  public AllianceFlipper(double fieldLengthMeters, double fieldWidthMeters, FlipMode mode) {
    if (!Double.isFinite(fieldLengthMeters) || fieldLengthMeters <= 0.0) {
      throw new IllegalArgumentException("fieldLengthMeters must be positive");
    }
    if (!Double.isFinite(fieldWidthMeters) || fieldWidthMeters <= 0.0) {
      throw new IllegalArgumentException("fieldWidthMeters must be positive");
    }
    this.fieldLengthMeters = fieldLengthMeters;
    this.fieldWidthMeters = fieldWidthMeters;
    this.mode = Objects.requireNonNull(mode, "mode must not be null");
  }

  /** Creates an alliance flipper using strongly typed WPILib {@link Distance} dimensions. */
  public AllianceFlipper(Distance fieldLength, Distance fieldWidth, FlipMode mode) {
    this(
        Objects.requireNonNull(fieldLength, "fieldLength must not be null").in(Units.Meters),
        Objects.requireNonNull(fieldWidth, "fieldWidth must not be null").in(Units.Meters),
        mode);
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
      case ROTATIONAL_180 ->
          new Translation2d(fieldLengthMeters - point.getX(), fieldWidthMeters - point.getY());
      case MIRROR_X -> new Translation2d(fieldLengthMeters - point.getX(), point.getY());
      case MIRROR_Y -> new Translation2d(point.getX(), fieldWidthMeters - point.getY());
    };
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

  public double getFieldLengthMeters() {
    return fieldLengthMeters;
  }

  public double getFieldWidthMeters() {
    return fieldWidthMeters;
  }

  public FlipMode getMode() {
    return mode;
  }
}
