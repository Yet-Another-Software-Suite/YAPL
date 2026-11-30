// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.util.Objects;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

/**
 * Lightweight, zero-dependency reflective importer that extracts physical drivetrain constants from
 * CTRE Phoenix 6 {@code TunerConstants} ({@code SwerveModuleConstants} instances for {@code
 * FrontLeft}, {@code FrontRight}, {@code BackLeft}, and {@code BackRight}) into a {@link
 * YaplUniversalConfig.Builder}.
 *
 * <p>Uses reflection against CTRE's public {@code SwerveModuleConstants} fields so {@code
 * yapl-core} never requires a compile-time Phoenix 6 dependency.
 */
public final class CtreSwerveConfigImporter {

  private CtreSwerveConfigImporter() {}

  /**
   * Extracts module X/Y locations, wheel radius, drive gear ratio, slip current limit, and speed at
   * 12 V from four CTRE {@code SwerveModuleConstants} instances.
   */
  public static YaplUniversalConfig.Builder importInto(
      Object frontLeft,
      Object frontRight,
      Object backLeft,
      Object backRight,
      YaplUniversalConfig.Builder builder) {
    Objects.requireNonNull(frontLeft, "frontLeft must not be null");
    Objects.requireNonNull(frontRight, "frontRight must not be null");
    Objects.requireNonNull(backLeft, "backLeft must not be null");
    Objects.requireNonNull(backRight, "backRight must not be null");
    Objects.requireNonNull(builder, "builder must not be null");
    builder.markImported("holonomicMode", true);

    Object[] mods = new Object[] {frontLeft, frontRight, backLeft, backRight};
    double[] xs = new double[4];
    double[] ys = new double[4];
    boolean allLocations = true;
    for (int i = 0; i < 4; i++) {
      Double x = toMeters(readFieldOrGetter(mods[i], "LocationX", "getLocationX"));
      Double y = toMeters(readFieldOrGetter(mods[i], "LocationY", "getLocationY"));
      if (x != null && y != null) {
        xs[i] = x;
        ys[i] = y;
      } else {
        allLocations = false;
      }
    }
    if (allLocations) {
      builder.importModuleLocations(xs[0], ys[0], xs[1], ys[1], xs[2], ys[2], xs[3], ys[3]);
    }

    Double wheelRadius = toMeters(readFieldOrGetter(frontLeft, "WheelRadius", "getWheelRadius"));
    if (wheelRadius != null && wheelRadius > 0.0) {
      builder.importDriveWheelRadiusMeters(wheelRadius);
    }

    Double gearRatio =
        toDouble(readFieldOrGetter(frontLeft, "DriveMotorGearRatio", "getDriveMotorGearRatio"));
    if (gearRatio != null && gearRatio > 0.0) {
      builder.importDriveGearing(gearRatio);
    }

    Double slipCurrent = toAmps(readFieldOrGetter(frontLeft, "SlipCurrent", "getSlipCurrent"));
    if (slipCurrent != null && slipCurrent > 0.0) {
      builder.importDriveCurrentLimitAmps(slipCurrent);
    }

    Double speedAt12V =
        toMetersPerSecond(readFieldOrGetter(frontLeft, "SpeedAt12Volts", "getSpeedAt12Volts"));
    if (speedAt12V != null && speedAt12V > 0.0) {
      builder.importMaxDriveSpeedMps(speedAt12V);
    }

    return builder;
  }

  private static Object readFieldOrGetter(Object target, String fieldName, String getterName) {
    try {
      Field f = target.getClass().getField(fieldName);
      return f.get(target);
    } catch (ReflectiveOperationException ignored) {
      // Fall back to public getter method.
    }
    try {
      Method m = target.getClass().getMethod(getterName);
      return m.invoke(target);
    } catch (ReflectiveOperationException ignored) {
      return null;
    }
  }

  private static Double toMeters(Object obj) {
    if (obj instanceof Distance d) {
      return d.in(Units.Meters);
    }
    return toDouble(obj);
  }

  private static Double toAmps(Object obj) {
    if (obj instanceof Current c) {
      return c.in(Units.Amps);
    }
    return toDouble(obj);
  }

  private static Double toMetersPerSecond(Object obj) {
    if (obj instanceof LinearVelocity v) {
      return v.in(Units.MetersPerSecond);
    }
    return toDouble(obj);
  }

  private static Double toDouble(Object obj) {
    return obj instanceof Number n ? n.doubleValue() : null;
  }
}
