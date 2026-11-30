// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import java.lang.reflect.Array;
import java.lang.reflect.Method;
import java.util.Collection;
import java.util.Objects;
import java.util.Optional;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

/**
 * Lightweight, zero-dependency reflective importer that extracts available drivetrain parameters
 * from a YAMS {@code SwerveDriveConfig} (Commands v2 or Commands v3) into a {@link
 * YaplUniversalConfig.Builder}.
 *
 * <p>Uses reflection against YAMS's public config getters so {@code yapl-core} never forces a YAMS
 * vendordep dependency onto teams using other swerve stacks.
 */
public final class YamsSwerveConfigImporter {

  private YamsSwerveConfigImporter() {}

  /**
   * Extracts module locations, wheel radius, drive gearing, drive current limit, maximum chassis
   * speed, and translation/rotation PID controllers from a YAMS {@code SwerveDriveConfig} instance.
   */
  public static YaplUniversalConfig.Builder importInto(
      Object yamsSwerveDriveConfig, YaplUniversalConfig.Builder builder) {
    Objects.requireNonNull(yamsSwerveDriveConfig, "yamsSwerveDriveConfig must not be null");
    Objects.requireNonNull(builder, "builder must not be null");
    builder.markImported("holonomicMode", true);

    Object maxSpeed =
        invokeFirst(
            yamsSwerveDriveConfig,
            "getMaximumChassisSpeed",
            "getMaximumModuleSpeed",
            "getMaxChassisSpeed");
    Double maxSpeedMps = toMetersPerSecond(unwrap(maxSpeed));
    if (maxSpeedMps != null && maxSpeedMps > 0.0) {
      builder.importMaxDriveSpeedMps(maxSpeedMps);
    }

    YaplPidGains transPid =
        extractPid(unwrap(invokeFirst(yamsSwerveDriveConfig, "getTranslationController")));
    if (transPid != null) {
      builder.importTranslationPid(transPid);
    }

    YaplPidGains rotPid =
        extractPid(unwrap(invokeFirst(yamsSwerveDriveConfig, "getRotationController")));
    if (rotPid != null) {
      builder.importRotationPid(rotPid);
    }

    Object rawModules =
        unwrap(
            invokeFirst(
                yamsSwerveDriveConfig, "getModules", "getModuleConfigs", "getSwerveModules"));
    Object[] modules = toObjectArray(rawModules);
    if (modules != null && modules.length >= 4) {
      double[] xs = new double[4];
      double[] ys = new double[4];
      boolean allLocations = true;
      for (int i = 0; i < 4; i++) {
        Object mod = modules[i];
        Object loc = unwrap(invokeFirst(mod, "getLocation", "getModuleLocation"));
        if (loc instanceof Translation2d t) {
          xs[i] = t.getX();
          ys[i] = t.getY();
        } else {
          allLocations = false;
        }
        if (i == 0) {
          extractModulePhysics(mod, builder);
        }
      }
      if (allLocations) {
        builder.importModuleLocations(xs[0], ys[0], xs[1], ys[1], xs[2], ys[2], xs[3], ys[3]);
      }
    }

    return builder;
  }

  private static void extractModulePhysics(Object module, YaplUniversalConfig.Builder builder) {
    Double wheelRadius =
        toMeters(unwrap(invokeFirst(module, "getWheelRadius", "getDriveWheelRadius")));
    if (wheelRadius == null) {
      Double wheelDiameter = toMeters(unwrap(invokeFirst(module, "getWheelDiameter")));
      if (wheelDiameter != null) {
        wheelRadius = 0.5 * wheelDiameter;
      }
    }
    if (wheelRadius != null && wheelRadius > 0.0) {
      builder.importDriveWheelRadiusMeters(wheelRadius);
    }

    Double gearing =
        toGearRatio(
            unwrap(invokeFirst(module, "getDriveGearing", "getGearing", "getDriveGearRatio")));
    if (gearing != null && gearing > 0.0) {
      builder.importDriveGearing(gearing);
    }

    Double currentAmps =
        toAmps(
            unwrap(
                invokeFirst(
                    module,
                    "getDriveStatorCurrentLimit",
                    "getStatorCurrentLimit",
                    "getDriveCurrentLimit")));
    if (currentAmps != null && currentAmps > 0.0) {
      builder.importDriveCurrentLimitAmps(currentAmps);
    }
  }

  private static YaplPidGains extractPid(Object pidObj) {
    if (pidObj == null) {
      return null;
    }
    Object rawP = invokeFirst(pidObj, "getP", "kP");
    Object rawI = invokeFirst(pidObj, "getI", "kI");
    Object rawD = invokeFirst(pidObj, "getD", "kD");
    if (rawP instanceof Number p && rawI instanceof Number i && rawD instanceof Number d) {
      return new YaplPidGains(p.doubleValue(), i.doubleValue(), d.doubleValue());
    }
    return null;
  }

  private static Object invokeFirst(Object target, String... methodNames) {
    for (String name : methodNames) {
      try {
        Method m = target.getClass().getMethod(name);
        return m.invoke(target);
      } catch (ReflectiveOperationException ignored) {
        // Try next candidate getter name.
      }
    }
    return null;
  }

  private static Object unwrap(Object value) {
    if (value instanceof Optional<?> opt) {
      return opt.orElse(null);
    }
    return value;
  }

  private static Object[] toObjectArray(Object raw) {
    if (raw == null) {
      return null;
    }
    if (raw instanceof Collection<?> col) {
      return col.toArray();
    }
    if (raw.getClass().isArray()) {
      int len = Array.getLength(raw);
      Object[] out = new Object[len];
      for (int i = 0; i < len; i++) {
        out[i] = Array.get(raw, i);
      }
      return out;
    }
    return null;
  }

  private static Double toMeters(Object obj) {
    if (obj instanceof Distance d) {
      return d.in(Units.Meters);
    }
    if (obj instanceof Number n) {
      return n.doubleValue();
    }
    return null;
  }

  private static Double toMetersPerSecond(Object obj) {
    if (obj instanceof LinearVelocity v) {
      return v.in(Units.MetersPerSecond);
    }
    if (obj instanceof Number n) {
      return n.doubleValue();
    }
    return null;
  }

  private static Double toAmps(Object obj) {
    if (obj instanceof Current c) {
      return c.in(Units.Amps);
    }
    if (obj instanceof Number n) {
      return n.doubleValue();
    }
    return null;
  }

  private static Double toGearRatio(Object obj) {
    if (obj instanceof Number n) {
      return n.doubleValue();
    }
    if (obj != null) {
      Object ratio = invokeFirst(obj, "getMechanismToRotorRatio", "getGearRatio", "asDouble");
      if (ratio instanceof Number n) {
        return n.doubleValue();
      }
    }
    return null;
  }
}
