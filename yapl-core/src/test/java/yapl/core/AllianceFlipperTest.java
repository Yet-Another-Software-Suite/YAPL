// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yapl.core.AllianceFlipper.FlipMode;

class AllianceFlipperTest {
  @Test
  void fuzzRoundTripAndDistancePreservationAcrossAllModes() {
    SplittableRandom rng = new SplittableRandom(20270301L);
    for (FlipMode mode : FlipMode.values()) {
      AllianceFlipper flipper = new AllianceFlipper(16.54, 8.21, mode);
      for (int i = 0; i < 1000; i++) {
        Pose2d a =
            new Pose2d(
                rng.nextDouble(-8.27, 8.27),
                rng.nextDouble(-4.105, 4.105),
                Rotation2d.fromRadians(rng.nextDouble(-Math.PI, Math.PI)));
        Pose2d b =
            new Pose2d(
                rng.nextDouble(-8.27, 8.27),
                rng.nextDouble(-4.105, 4.105),
                Rotation2d.fromRadians(rng.nextDouble(-Math.PI, Math.PI)));

        Pose2d roundTrip = flipper.flip(flipper.flip(a));
        assertEquals(a.getX(), roundTrip.getX(), 1e-9);
        assertEquals(a.getY(), roundTrip.getY(), 1e-9);
        assertEquals(0.0, a.getRotation().minus(roundTrip.getRotation()).getRadians(), 1e-9);

        double dOrig = a.getTranslation().getDistance(b.getTranslation());
        double dFlip =
            flipper.flip(a.getTranslation()).getDistance(flipper.flip(b.getTranslation()));
        assertEquals(dOrig, dFlip, 1e-9);
      }
    }
  }

  @Test
  void bothCoordinateSystemsFlipToTheSamePhysicalPose() {
    double length = 16.541;
    double width = 8.069;
    SplittableRandom rng = new SplittableRandom(20270401L);
    for (FlipMode mode : FlipMode.values()) {
      AllianceFlipper centered = new AllianceFlipper(length, width, mode);
      AllianceFlipper blueWall =
          new AllianceFlipper(length, width, mode, FieldCoordinateSystem.BLUE_WALL);
      for (int i = 0; i < 200; i++) {
        Pose2d bluePose =
            new Pose2d(
                rng.nextDouble(0.0, length),
                rng.nextDouble(0.0, width),
                Rotation2d.fromRadians(rng.nextDouble(-Math.PI, Math.PI)));
        Pose2d expected = blueWall.flip(bluePose);
        Pose2d actual =
            FieldCoordinateSystem.centerRedToBlueWall(
                centered.flip(FieldCoordinateSystem.blueWallToCenterRed(bluePose, length, width)),
                length,
                width);
        assertEquals(expected.getX(), actual.getX(), 1e-9);
        assertEquals(expected.getY(), actual.getY(), 1e-9);
        assertEquals(0.0, expected.getRotation().minus(actual.getRotation()).getRadians(), 1e-9);
      }
    }
  }

  @Test
  void centeredFlipNegatesCoordinatesWhateverTheFieldSize() {
    Pose2d pose = new Pose2d(5.0, 1.5, Rotation2d.fromDegrees(150.0));
    for (double width : new double[] {8.069, 8.21}) {
      Pose2d rotated = new AllianceFlipper(16.541, width, FlipMode.ROTATIONAL_180).flip(pose);
      assertEquals(-5.0, rotated.getX(), 1e-9);
      assertEquals(-1.5, rotated.getY(), 1e-9);
      assertEquals(-30.0, rotated.getRotation().getDegrees(), 1e-6);

      Pose2d mirrored = new AllianceFlipper(16.541, width, FlipMode.MIRROR_X).flip(pose);
      assertEquals(-5.0, mirrored.getX(), 1e-9);
      assertEquals(1.5, mirrored.getY(), 1e-9);
      assertEquals(30.0, mirrored.getRotation().getDegrees(), 1e-6);
    }
  }

  @Test
  void blueWallFlipperReflectsAboutTheFieldDimensions() {
    AllianceFlipper flipper =
        new AllianceFlipper(
            16.541, 8.069, FlipMode.ROTATIONAL_180, FieldCoordinateSystem.BLUE_WALL);
    Pose2d red = flipper.flip(new Pose2d(2.0, 3.0, Rotation2d.ZERO));
    assertEquals(14.541, red.getX(), 1e-9);
    assertEquals(5.069, red.getY(), 1e-9);
    assertEquals(FieldCoordinateSystem.BLUE_WALL, flipper.getCoordinateSystem());
    assertEquals(
        FieldCoordinateSystem.CENTER_RED,
        new AllianceFlipper(16.541, 8.069, FlipMode.NONE).getCoordinateSystem());
  }
}
