// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.nav.NavGrid;

class FieldCoordinateSystemTest {
  private static final double FIELD_L = 16.541;
  private static final double FIELD_W = 8.069;

  @Test
  void blueWallAndCenterRedConversionsAreExactInvolutions() {
    Pose2d bluePose = new Pose2d(2.0, 1.5, Rotation2d.fromDegrees(30.0));
    Pose2d centerPose = FieldCoordinateSystem.blueWallToCenterRed(bluePose, FIELD_L, FIELD_W);

    assertEquals(0.5 * FIELD_L - 2.0, centerPose.getX(), 1e-9);
    assertEquals(0.5 * FIELD_W - 1.5, centerPose.getY(), 1e-9);
    assertEquals(-150.0, centerPose.getRotation().getDegrees(), 1e-6);

    Pose2d roundTrip = FieldCoordinateSystem.centerRedToBlueWall(centerPose, FIELD_L, FIELD_W);
    assertEquals(bluePose.getX(), roundTrip.getX(), 1e-9);
    assertEquals(bluePose.getY(), roundTrip.getY(), 1e-9);
    assertEquals(bluePose.getRotation().getDegrees(), roundTrip.getRotation().getDegrees(), 1e-6);
  }

  /** Ground truth: tag 1 in WPILib's {@code 2026-rebuilt-welded.json} AprilTag layout. */
  @Test
  void weldedAprilTag1MatchesWpilibGroundTruthInBothCoordinateSystems() {
    double weldedLengthMeters = 16.541;
    double weldedWidthMeters = 8.069;
    Pose2d blueWallTag1 = new Pose2d(11.8779798, 7.4247756, Rotation2d.fromDegrees(180.0));
    Pose2d centerRedTag1 = new Pose2d(-3.6074798, -3.3902756, Rotation2d.fromDegrees(0.0));

    assertPoseEquals(
        centerRedTag1,
        FieldCoordinateSystem.blueWallToCenterRed(
            blueWallTag1, weldedLengthMeters, weldedWidthMeters));
    assertPoseEquals(
        blueWallTag1,
        FieldCoordinateSystem.centerRedToBlueWall(
            centerRedTag1, weldedLengthMeters, weldedWidthMeters));
  }

  @Test
  void centerRedAllianceFlippingIsDimensionIndependent() {
    Pose2d pose = new Pose2d(3.2, -1.4, Rotation2d.fromDegrees(45.0));

    Pose2d rot180 =
        FieldCoordinateSystem.CENTER_RED.flipPose(
            pose, AllianceFlipper.FlipMode.ROTATIONAL_180, FIELD_L, FIELD_W);
    assertEquals(-3.2, rot180.getX(), 1e-9);
    assertEquals(1.4, rot180.getY(), 1e-9);
    assertEquals(-135.0, rot180.getRotation().getDegrees(), 1e-6);

    Pose2d mirrorX =
        FieldCoordinateSystem.CENTER_RED.flipPose(
            pose, AllianceFlipper.FlipMode.MIRROR_X, FIELD_L, FIELD_W);
    assertEquals(-3.2, mirrorX.getX(), 1e-9);
    assertEquals(-1.4, mirrorX.getY(), 1e-9);
    assertEquals(135.0, mirrorX.getRotation().getDegrees(), 1e-6);

    ChassisVelocities flippedVel =
        FieldCoordinateSystem.rotateFieldVelocities180(new ChassisVelocities(2.0, -1.0, 0.5));
    assertEquals(-2.0, flippedVel.vx, 1e-9);
    assertEquals(1.0, flippedVel.vy, 1e-9);
    assertEquals(0.5, flippedVel.omega, 1e-9);
  }

  @Test
  void navGridSupportsNegativeCenterRedCoordinatesAndLegacyBlueWallDefaults() {
    NavGrid legacy = new NavGrid(FIELD_L, FIELD_W, 0.20);
    assertEquals(FieldCoordinateSystem.BLUE_WALL, legacy.getCoordinateSystem());
    assertEquals(0.0, legacy.getOriginXMeters(), 1e-9);

    NavGrid centerGrid = new NavGrid(FIELD_L, FIELD_W, 0.20, FieldCoordinateSystem.CENTER_RED);
    assertEquals(FieldCoordinateSystem.CENTER_RED, centerGrid.getCoordinateSystem());
    assertEquals(-0.5 * FIELD_L, centerGrid.getOriginXMeters(), 1e-9);
    assertEquals(-0.5 * FIELD_W, centerGrid.getOriginYMeters(), 1e-9);

    centerGrid.addStaticRect(-0.5, -0.5, 0.5, 0.5, 0.0);
    assertTrue(centerGrid.isStaticBlocked(centerGrid.worldToCol(0.0), centerGrid.worldToRow(0.0)));
    assertFalse(
        centerGrid.isStaticBlocked(centerGrid.worldToCol(-4.0), centerGrid.worldToRow(-2.0)));

    Translation2d snapped =
        centerGrid.snapToNearestWalkable(new Translation2d(0.0, 0.0)).orElseThrow();
    assertTrue(Math.hypot(snapped.getX(), snapped.getY()) >= 0.5);
  }

  /** Compares headings by their difference, so that -180 and 180 degrees count as equal. */
  private static void assertPoseEquals(Pose2d expected, Pose2d actual) {
    assertEquals(expected.getX(), actual.getX(), 1e-9);
    assertEquals(expected.getY(), actual.getY(), 1e-9);
    assertEquals(0.0, actual.getRotation().minus(expected.getRotation()).getRadians(), 1e-9);
  }
}
