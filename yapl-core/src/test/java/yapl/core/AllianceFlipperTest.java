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
                rng.nextDouble(0.0, 16.54),
                rng.nextDouble(0.0, 8.21),
                Rotation2d.fromRadians(rng.nextDouble(-Math.PI, Math.PI)));
        Pose2d b =
            new Pose2d(
                rng.nextDouble(0.0, 16.54),
                rng.nextDouble(0.0, 8.21),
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
}
