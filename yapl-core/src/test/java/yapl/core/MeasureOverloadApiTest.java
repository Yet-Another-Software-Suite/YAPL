// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import org.junit.jupiter.api.Test;
import org.wpilib.units.Units;
import yapl.core.config.MotionProfile;

class MeasureOverloadApiTest {
  @Test
  void allianceFlipperAcceptsWpilibDistanceMeasures() {
    AllianceFlipper flipper =
        new AllianceFlipper(
            Units.Meters.of(16.54), Units.Meters.of(8.21), AllianceFlipper.FlipMode.ROTATIONAL_180);
    assertEquals(16.54, flipper.fieldLength().in(Units.Meters), 1e-9);
    assertEquals(8.21, flipper.fieldWidth().in(Units.Meters), 1e-9);
    assertThrows(
        NullPointerException.class,
        () -> new AllianceFlipper(null, Units.Meters.of(8.21), AllianceFlipper.FlipMode.NONE));
  }

  @Test
  void motionProfileFactoryConvertsWpilibUnitsCleanly() {
    MotionProfile profile =
        MotionProfile.of(
            Units.MetersPerSecond.of(4.5),
            Units.MetersPerSecondPerSecond.of(8.0),
            Units.DegreesPerSecond.of(360.0),
            Units.DegreesPerSecondPerSecond.of(720.0),
            Units.Volts.of(12.0),
            Units.Centimeters.of(5.0),
            Units.Degrees.of(3.0),
            Units.Meters.of(0.5));
    assertEquals(4.5, profile.maxLinearVelocityMps(), 1e-9);
    assertEquals(360.0, profile.maxAngularVelocityDegPerSec(), 1e-9);
    assertEquals(0.05, profile.endTranslationToleranceMeters(), 1e-9);
    assertEquals(3.0, profile.endRotationToleranceDeg(), 1e-9);
    assertThrows(
        NullPointerException.class,
        () ->
            MotionProfile.of(
                null,
                Units.MetersPerSecondPerSecond.of(8.0),
                Units.RadiansPerSecond.of(6.0),
                Units.RadiansPerSecondPerSecond.of(12.0)));
  }
}
