// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;

/**
 * Zero-dependency importer that reads a team's YAGSL {@code deploy/swerve/} JSON directory and
 * populates a {@link YaplUniversalConfig.Builder}.
 *
 * <p>Supports both the YAGSL 2027 schema ({@code gearing}, {@code statorCurrentLimit}, and {@code
 * <controller>_<motor>} device type strings) and pre-2026.8.05 legacy schemas ({@code
 * conversionFactors}, {@code currentLimit}, {@code robotMass}, {@code
 * wheelGripCoefficientOfFriction}, {@code optimalVoltage}, and {@code controllerproperties.json}).
 */
public final class YagslConfigImporter {

  private static final double INCHES_TO_METERS = 0.0254;
  private static final double LBS_TO_KG = 0.45359237;

  private YagslConfigImporter() {}

  /**
   * Reads {@code swerveDir} (typically {@code src/main/deploy/swerve}) and applies every recognized
   * physical, module-location, motor, and PID value onto {@code builder}.
   */
  @SuppressWarnings("unchecked")
  public static YaplUniversalConfig.Builder importInto(
      Path swerveDir, YaplUniversalConfig.Builder builder) throws IOException {
    Objects.requireNonNull(swerveDir, "swerveDir must not be null");
    Objects.requireNonNull(builder, "builder must not be null");

    Path swerveDrivePath = swerveDir.resolve("swervedrive.json");
    if (!Files.isRegularFile(swerveDrivePath)) {
      throw new IOException("YAGSL swervedrive.json not found in " + swerveDir);
    }

    Map<String, Object> swerveRoot =
        SimpleJsonCodec.parseObject(Files.readString(swerveDrivePath, StandardCharsets.UTF_8));
    builder.markImported("holonomicMode", true);

    if (swerveRoot.get("maxSpeed") instanceof Number maxSpeed && maxSpeed.doubleValue() > 0.0) {
      builder.importMaxDriveSpeedMps(maxSpeed.doubleValue());
    }

    Path modulesDir = swerveDir.resolve("modules");
    Path physPath = modulesDir.resolve("physicalproperties.json");
    if (Files.isRegularFile(physPath)) {
      parsePhysicalProperties(
          SimpleJsonCodec.parseObject(Files.readString(physPath, StandardCharsets.UTF_8)),
          builder);
    }

    if (swerveRoot.get("modules") instanceof List<?> moduleFiles && moduleFiles.size() >= 4) {
      double[] xs = new double[4];
      double[] ys = new double[4];
      boolean allLocationsFound = true;
      for (int i = 0; i < 4; i++) {
        String filename = String.valueOf(moduleFiles.get(i));
        Path modPath = resolveModulePath(swerveDir, modulesDir, filename);
        if (!Files.isRegularFile(modPath)) {
          allLocationsFound = false;
          continue;
        }
        Map<String, Object> modRoot =
            SimpleJsonCodec.parseObject(Files.readString(modPath, StandardCharsets.UTF_8));
        if (modRoot.get("location") instanceof Map<?, ?> locMap) {
          Double frontIn = asDouble(locMap.get("front"));
          Double leftIn = asDouble(locMap.get("left"));
          if (frontIn != null && leftIn != null) {
            xs[i] = frontIn * INCHES_TO_METERS;
            ys[i] = leftIn * INCHES_TO_METERS;
          } else {
            allLocationsFound = false;
          }
        } else {
          allLocationsFound = false;
        }

        if (i == 0 && modRoot.get("drive") instanceof Map<?, ?> driveMap) {
          Object rawType = driveMap.get("type");
          if (rawType instanceof String typeStr) {
            String mapped = mapYagslMotorType(typeStr);
            if (mapped != null) {
              builder.importDriveMotorType(mapped);
            }
          }
        }
      }
      if (allLocationsFound) {
        builder.importModuleLocations(xs[0], ys[0], xs[1], ys[1], xs[2], ys[2], xs[3], ys[3]);
      }
    }

    Path controllerPropsPath = swerveDir.resolve("controllerproperties.json");
    if (Files.isRegularFile(controllerPropsPath)) {
      Map<String, Object> ctrlRoot =
          SimpleJsonCodec.parseObject(
              Files.readString(controllerPropsPath, StandardCharsets.UTF_8));
      if (ctrlRoot.get("heading") instanceof Map<?, ?> headingMap) {
        Double p = asDouble(headingMap.get("p"));
        Double i = asDouble(headingMap.get("i"));
        Double d = asDouble(headingMap.get("d"));
        if (p != null) {
          builder.importRotationPid(
              new YaplPidGains(p, i != null ? i : 0.0, d != null ? d : 0.0));
        }
      }
    }

    return builder;
  }

  private static Path resolveModulePath(Path swerveDir, Path modulesDir, String filename) {
    Path inModules = modulesDir.resolve(filename);
    if (Files.isRegularFile(inModules)) {
      return inModules;
    }
    return swerveDir.resolve(filename);
  }

  private static void parsePhysicalProperties(
      Map<String, Object> phys, YaplUniversalConfig.Builder builder) {
    Map<?, ?> driveGearingMap = null;
    if (phys.get("gearing") instanceof Map<?, ?> gearing
        && gearing.get("drive") instanceof Map<?, ?> drive) {
      driveGearingMap = drive;
    } else if (phys.get("conversionFactors") instanceof Map<?, ?> cf
        && cf.get("drive") instanceof Map<?, ?> drive) {
      driveGearingMap = drive;
    }

    if (driveGearingMap != null) {
      Double ratio = asDouble(driveGearingMap.get("gearRatio"));
      if (ratio != null && ratio > 0.0) {
        builder.importDriveGearing(ratio);
      }
      Double diameterIn = asDouble(driveGearingMap.get("diameter"));
      if (diameterIn != null && diameterIn > 0.0) {
        builder.importDriveWheelRadiusMeters(0.5 * diameterIn * INCHES_TO_METERS);
      }
    }

    Map<?, ?> currentLimitMap = null;
    if (phys.get("statorCurrentLimit") instanceof Map<?, ?> sc) {
      currentLimitMap = sc;
    } else if (phys.get("currentLimit") instanceof Map<?, ?> cl) {
      currentLimitMap = cl;
    }
    if (currentLimitMap != null) {
      Double driveAmps = asDouble(currentLimitMap.get("drive"));
      if (driveAmps != null && driveAmps > 0.0) {
        builder.importDriveCurrentLimitAmps(driveAmps);
      }
    }

    Double cof = asDouble(phys.get("wheelGripCoefficientOfFriction"));
    if (cof != null && cof > 0.0) {
      builder.importWheelCof(cof);
    }

    Double optimalVoltage = asDouble(phys.get("optimalVoltage"));
    if (optimalVoltage != null && optimalVoltage > 0.0) {
      builder.importNominalVoltage(optimalVoltage);
    }

    Double robotMassLbs = asDouble(phys.get("robotMass"));
    if (robotMassLbs != null && robotMassLbs > 0.0) {
      builder.importRobotMassKg(robotMassLbs * LBS_TO_KG);
    }
  }

  static String mapYagslMotorType(String yagslType) {
    if (yagslType == null || yagslType.isBlank()) {
      return null;
    }
    String lower = yagslType.toLowerCase(Locale.ROOT);
    if (lower.contains("krakenx60") || lower.contains("kraken_x60")) {
      return lower.contains("foc") ? "krakenX60FOC" : "krakenX60";
    }
    if (lower.contains("falcon")) {
      return lower.contains("foc") ? "falcon500FOC" : "falcon500";
    }
    if (lower.contains("vortex") || lower.contains("sparkflex")) {
      return "vortex";
    }
    if (lower.contains("neo")) {
      return "NEO";
    }
    if (lower.contains("minicim")) {
      return "miniCIM";
    }
    if (lower.contains("cim")) {
      return "CIM";
    }
    return null;
  }

  private static Double asDouble(Object value) {
    return value instanceof Number n ? n.doubleValue() : null;
  }
}
