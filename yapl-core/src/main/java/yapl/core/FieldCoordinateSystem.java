// Copyright (c) 2026 Yet Another Pathing Library (YAPL) Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import java.util.Objects;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Field coordinate system conventions supported by YAPL during the 2026-to-2027 Systemcore
 * transition.
 *
 * <p><b>2027 Transition Notice:</b> {@link #BLUE_WALL} is supported natively for legacy 2026
 * REBUILT testing. Once the 2027 FRC game is released, all of YAPL (core library, {@code NavGrid},
 * {@code AllianceFlipper}, {@code YaplPath}, and YAPL Studio) will be updated to use {@link
 * #CENTER_RED} exclusively.
 */
public enum FieldCoordinateSystem {
  /**
   * WPILib 2027 Systemcore unified FRC/FTC standard: origin {@code (0, 0)} at the center of the
   * field, {@code +X} facing away from the Red alliance wall toward Blue, {@code +Y} to the left
   * (NWU), and counter-clockwise positive rotation.
   */
  CENTER_RED,

  /**
   * Legacy FRC 2023-2026 standard: origin {@code (0, 0)} at the rightmost corner of the Blue
   * alliance wall, {@code +X} facing away from Blue toward Red, {@code +Y} to the left (NWU), and
   * counter-clockwise positive rotation. Retained for legacy 2026 testing until 2027 kickoff.
   */
  BLUE_WALL;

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
        blueWallPose.getRotation().plus(Rotation2d.kPi));
  }

  /** Converts a pose from WPILib 2027 {@link #CENTER_RED} to legacy {@link #BLUE_WALL}. */
  public static Pose2d centerRedToBlueWall(
      Pose2d centerRedPose, double fieldLengthMeters, double fieldWidthMeters) {
    Objects.requireNonNull(centerRedPose, "centerRedPose must not be null");
    return new Pose2d(
        centerRedToBlueWall(centerRedPose.getTranslation(), fieldLengthMeters, fieldWidthMeters),
        centerRedPose.getRotation().plus(Rotation2d.kPi));
  }

  /** Converts field-relative velocities between {@link #BLUE_WALL} and {@link #CENTER_RED}. */
  public static ChassisVelocities rotateFieldVelocities180(ChassisVelocities velocities) {
    Objects.requireNonNull(velocities, "velocities must not be null");
    return new ChassisVelocities(
        -velocities.vxMetersPerSecond,
        -velocities.vyMetersPerSecond,
        velocities.omegaRadiansPerSecond);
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
    return mode == AllianceFlipper.FlipMode.ROTATIONAL_180
        ? rotation.plus(Rotation2d.kPi)
        : Rotation2d.kPi.minus(rotation);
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

  /** Returns the minimum Y bound (in meters) for a field of width {@code fieldWidthMeters}. */
  public double minY(double fieldWidthMeters) {
    return this == CENTER_RED ? -0.5 * fieldWidthMeters : 0.0;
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
