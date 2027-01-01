// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import java.util.Objects;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Field coordinate systems supported by YAPL.
 *
 * <p>{@link #CENTER_RED} is the WPILib 2027 field origin and the default for {@code NavGrid},
 * {@code AllianceFlipper}, {@code AutoPath}, {@code PathImporter}, and YAPL Studio. {@link
 * #BLUE_WALL} is the 2023-2026 origin. Pass it to a constructor to keep using it. All parts of one
 * robot program must use the same system, including the pose estimator.
 */
public enum FieldCoordinateSystem {
  /**
   * WPILib 2027 SystemCore unified FRC/FTC standard and YAPL's default: origin {@code (0, 0)} at the center of the
   * field, {@code +X} facing away from the Red alliance wall toward Blue, {@code +Y} to the left
   * (NWU), and counter-clockwise positive rotation.
   */
  CENTER_RED,

  /**
   * Legacy FRC 2023-2026 standard: origin {@code (0, 0)} at the rightmost corner of the Blue
   * alliance wall, {@code +X} facing away from Blue toward Red, {@code +Y} to the left (NWU), and
   * counter-clockwise positive rotation.
   */
  BLUE_WALL;

  /**
   * Root-level key that names the coordinate system of a YAPL JSON file. The value is {@code
   * "CENTER_RED"} or {@code "BLUE_WALL"}.
   */
  public static final String JSON_KEY = "fieldCoordinateSystem";

  /**
   * Returns the coordinate system a JSON file was written in.
   *
   * @param marker value of {@link #JSON_KEY} in the file, or {@code null} if the file has none
   * @param stated system given by the caller, or {@code null} if the caller gave none
   * @return the marked or stated system, or {@link #BLUE_WALL} when there is neither, because files
   *     without a marker come from tools that use the 2023-2026 origin
   * @throws IllegalArgumentException if the marker is not a known system or contradicts {@code
   *     stated}
   */
  public static FieldCoordinateSystem resolveFileSystem(
      Object marker, FieldCoordinateSystem stated) {
    if (marker == null) {
      return stated != null ? stated : BLUE_WALL;
    }
    for (FieldCoordinateSystem system : values()) {
      if (system.name().equals(marker)) {
        if (stated != null && stated != system) {
          throw new IllegalArgumentException(
              "File is marked " + system + " but was loaded as " + stated);
        }
        return system;
      }
    }
    throw new IllegalArgumentException("Unknown " + JSON_KEY + " in file: " + marker);
  }

  /**
   * Converts a point from legacy {@link #BLUE_WALL} to WPILib 2027 {@link #CENTER_RED}.
   *
   * <p>The transform shifts the origin to {@code (L/2, W/2)} and rotates axes by 180 degrees.
   */
  public static Translation2d blueWallToCenterRed(
      Translation2d blueWallPoint, double fieldLengthMeters, double fieldWidthMeters) {
    Objects.requireNonNull(blueWallPoint, "blueWallPoint must not be null");
    requirePositiveField(fieldLengthMeters, fieldWidthMeters);
    return new Translation2d(
        0.5 * fieldLengthMeters - blueWallPoint.getX(),
        0.5 * fieldWidthMeters - blueWallPoint.getY());
  }

  /** Converts a point from WPILib 2027 {@link #CENTER_RED} to legacy {@link #BLUE_WALL}. */
  public static Translation2d centerRedToBlueWall(
      Translation2d centerRedPoint, double fieldLengthMeters, double fieldWidthMeters) {
    Objects.requireNonNull(centerRedPoint, "centerRedPoint must not be null");
    requirePositiveField(fieldLengthMeters, fieldWidthMeters);
    return new Translation2d(
        0.5 * fieldLengthMeters - centerRedPoint.getX(),
        0.5 * fieldWidthMeters - centerRedPoint.getY());
  }

  /** Converts a pose from legacy {@link #BLUE_WALL} to WPILib 2027 {@link #CENTER_RED}. */
  public static Pose2d blueWallToCenterRed(
      Pose2d blueWallPose, double fieldLengthMeters, double fieldWidthMeters) {
    Objects.requireNonNull(blueWallPose, "blueWallPose must not be null");
    return new Pose2d(
        blueWallToCenterRed(blueWallPose.getTranslation(), fieldLengthMeters, fieldWidthMeters),
        blueWallPose.getRotation().plus(new Rotation2d(Math.PI)));
  }

  /** Converts a pose from WPILib 2027 {@link #CENTER_RED} to legacy {@link #BLUE_WALL}. */
  public static Pose2d centerRedToBlueWall(
      Pose2d centerRedPose, double fieldLengthMeters, double fieldWidthMeters) {
    Objects.requireNonNull(centerRedPose, "centerRedPose must not be null");
    return new Pose2d(
        centerRedToBlueWall(centerRedPose.getTranslation(), fieldLengthMeters, fieldWidthMeters),
        centerRedPose.getRotation().plus(new Rotation2d(Math.PI)));
  }

  /** Converts field-relative velocities between {@link #BLUE_WALL} and {@link #CENTER_RED}. */
  public static ChassisVelocities rotateFieldVelocities180(ChassisVelocities velocities) {
    Objects.requireNonNull(velocities, "velocities must not be null");
    return new ChassisVelocities(-velocities.vx, -velocities.vy, velocities.omega);
  }

  /**
   * Flips a translation to the opposing alliance in this coordinate system.
   *
   * <p>In {@link #CENTER_RED}, flipping is independent of field dimensions.
   */
  public Translation2d flipTranslation(
      Translation2d point,
      AllianceFlipper.FlipMode mode,
      double fieldLengthMeters,
      double fieldWidthMeters) {
    Objects.requireNonNull(point, "point must not be null");
    Objects.requireNonNull(mode, "mode must not be null");
    if (this == CENTER_RED) {
      return mode == AllianceFlipper.FlipMode.ROTATIONAL_180
          ? new Translation2d(-point.getX(), -point.getY())
          : new Translation2d(-point.getX(), point.getY());
    }
    requirePositiveField(fieldLengthMeters, fieldWidthMeters);
    return mode == AllianceFlipper.FlipMode.ROTATIONAL_180
        ? new Translation2d(fieldLengthMeters - point.getX(), fieldWidthMeters - point.getY())
        : new Translation2d(fieldLengthMeters - point.getX(), point.getY());
  }

  /** Flips a heading to the opposing alliance for the given symmetry mode. */
  public Rotation2d flipRotation(Rotation2d rotation, AllianceFlipper.FlipMode mode) {
    Objects.requireNonNull(rotation, "rotation must not be null");
    Objects.requireNonNull(mode, "mode must not be null");
    Rotation2d pi = new Rotation2d(Math.PI);
    return mode == AllianceFlipper.FlipMode.ROTATIONAL_180 ? rotation.plus(pi) : pi.minus(rotation);
  }

  /** Flips a pose to the opposing alliance in this coordinate system. */
  public Pose2d flipPose(
      Pose2d pose,
      AllianceFlipper.FlipMode mode,
      double fieldLengthMeters,
      double fieldWidthMeters) {
    Objects.requireNonNull(pose, "pose must not be null");
    return new Pose2d(
        flipTranslation(pose.getTranslation(), mode, fieldLengthMeters, fieldWidthMeters),
        flipRotation(pose.getRotation(), mode));
  }

  /** Returns the minimum X bound (in meters) for a field of length {@code fieldLengthMeters}. */
  public double minX(double fieldLengthMeters) {
    return this == CENTER_RED ? -0.5 * fieldLengthMeters : 0.0;
  }

  /** Returns the maximum X bound (in meters) for a field of length {@code fieldLengthMeters}. */
  public double maxX(double fieldLengthMeters) {
    return this == CENTER_RED ? 0.5 * fieldLengthMeters : fieldLengthMeters;
  }

  /** Returns the minimum Y bound (in meters) for a field of width {@code fieldWidthMeters}. */
  public double minY(double fieldWidthMeters) {
    return this == CENTER_RED ? -0.5 * fieldWidthMeters : 0.0;
  }

  /** Returns the maximum Y bound (in meters) for a field of width {@code fieldWidthMeters}. */
  public double maxY(double fieldWidthMeters) {
    return this == CENTER_RED ? 0.5 * fieldWidthMeters : fieldWidthMeters;
  }

  /**
   * Returns {@code true} if {@code (xMeters, yMeters)} is finite and lies inside the field bounds
   * inset by {@code marginMeters} on every wall.
   */
  public boolean isWithinBounds(
      double xMeters,
      double yMeters,
      double fieldLengthMeters,
      double fieldWidthMeters,
      double marginMeters) {
    requirePositiveField(fieldLengthMeters, fieldWidthMeters);
    if (!Double.isFinite(marginMeters) || marginMeters < 0.0) {
      throw new IllegalArgumentException("marginMeters must be finite and >= 0");
    }
    if (!Double.isFinite(xMeters) || !Double.isFinite(yMeters)) {
      return false;
    }
    double loX = minX(fieldLengthMeters) + marginMeters;
    double hiX = maxX(fieldLengthMeters) - marginMeters;
    double loY = minY(fieldWidthMeters) + marginMeters;
    double hiY = maxY(fieldWidthMeters) - marginMeters;
    return loX <= hiX
        && loY <= hiY
        && xMeters >= loX
        && xMeters <= hiX
        && yMeters >= loY
        && yMeters <= hiY;
  }

  private static void requirePositiveField(double lengthMeters, double widthMeters) {
    if (!Double.isFinite(lengthMeters) || lengthMeters <= 0.0) {
      throw new IllegalArgumentException("fieldLengthMeters must be positive");
    }
    if (!Double.isFinite(widthMeters) || widthMeters <= 0.0) {
      throw new IllegalArgumentException("fieldWidthMeters must be positive");
    }
  }
}
