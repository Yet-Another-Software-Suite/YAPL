// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;

/**
 * Read-modify-write synchronizer for Choreo {@code .chor} project files derived from a {@link
 * YaplRobotPhysicalSpec} or resolved {@link YaplLibraryConfig}.
 *
 * <p>Wraps every numeric robot parameter in Choreo's {@code {"exp": "...", "val": <SI double>}}
 * expression schema, enforces left-right module symmetry, and preserves user-managed {@code
 * variables}, {@code generationFeatures}, and {@code codegen} blocks.
 */
public final class ChoreoConfigSync {

  private static final double NUMERIC_TOLERANCE = 1e-6;

  private ChoreoConfigSync() {}

  /** Merges {@code spec} into an existing Choreo {@code .chor} JSON string. */
  @SuppressWarnings("unchecked")
  public static String mergeChorJson(String existingChorJson, YaplRobotPhysicalSpec spec) {
    Objects.requireNonNull(spec, "spec must not be null");
    if (!spec.isLeftRightSymmetric()) {
      throw new IllegalArgumentException(
          "Choreo .chor schema requires left-right symmetric swerve modules "
              + "(flModuleX==frModuleX, flModuleY==-frModuleY, "
              + "blModuleX==brModuleX, blModuleY==-brModuleY)");
    }
    Map<String, Object> root = SimpleJsonCodec.parseObject(existingChorJson);
    Map<String, Object> config =
        root.get("config") instanceof Map<?, ?> existingCfg
            ? (Map<String, Object>) existingCfg
            : new LinkedHashMap<>();
    applySpecToChoreoConfig(config, spec);
    root.put("config", config);
    return SimpleJsonCodec.toPrettyJson(root);
  }

  /** Merges a resolved {@link YaplLibraryConfig} into an existing Choreo {@code .chor} JSON. */
  public static String mergeChorJson(String existingChorJson, YaplLibraryConfig config) {
    Objects.requireNonNull(config, "config must not be null");
    return mergeChorJson(existingChorJson, config.physicalSpec());
  }

  /** Performs an in-place read-modify-write update of a Choreo {@code .chor} file. */
  public static void syncChorFile(Path chorPath, YaplRobotPhysicalSpec spec) throws IOException {
    Objects.requireNonNull(chorPath, "chorPath must not be null");
    String existing =
        Files.exists(chorPath) ? Files.readString(chorPath, StandardCharsets.UTF_8) : null;
    String merged = mergeChorJson(existing, spec);
    Path parent = chorPath.getParent();
    if (parent != null) {
      Files.createDirectories(parent);
    }
    Files.writeString(chorPath, merged, StandardCharsets.UTF_8);
  }

  /** Performs an in-place read-modify-write update of a Choreo {@code .chor} file. */
  public static void syncChorFile(Path chorPath, YaplLibraryConfig config) throws IOException {
    Objects.requireNonNull(config, "config must not be null");
    syncChorFile(chorPath, config.physicalSpec());
  }

  /** Checks whether an existing {@code .chor} JSON {@code config} matches {@code spec}. */
  public static boolean isChorInSync(String existingChorJson, YaplRobotPhysicalSpec spec) {
    return findChorMismatches(existingChorJson, spec).isEmpty();
  }

  /** Checks whether an existing {@code .chor} JSON matches a resolved {@link YaplLibraryConfig}. */
  public static boolean isChorInSync(String existingChorJson, YaplLibraryConfig config) {
    Objects.requireNonNull(config, "config must not be null");
    return findChorMismatches(existingChorJson, config.physicalSpec()).isEmpty();
  }

  /** Returns field-level mismatch descriptions for a Choreo {@code .chor} JSON string. */
  public static List<String> findChorMismatches(String existingChorJson, YaplLibraryConfig config) {
    Objects.requireNonNull(config, "config must not be null");
    return findChorMismatches(existingChorJson, config.physicalSpec());
  }

  /** Returns field-level mismatch descriptions for a Choreo {@code .chor} JSON string. */
  @SuppressWarnings("unchecked")
  public static List<String> findChorMismatches(
      String existingChorJson, YaplRobotPhysicalSpec spec) {
    Objects.requireNonNull(spec, "spec must not be null");
    List<String> mismatches = new ArrayList<>();
    if (!spec.isLeftRightSymmetric()) {
      mismatches.add("Choreo requires left-right symmetric swerve modules");
      return mismatches;
    }
    if (existingChorJson == null || existingChorJson.isBlank()) {
      mismatches.add("Choreo .chor file is empty");
      return mismatches;
    }
    Map<String, Object> root = SimpleJsonCodec.parseObject(existingChorJson);
    if (!(root.get("config") instanceof Map<?, ?> rawActual)) {
      mismatches.add("Choreo .chor file is missing 'config' object");
      return mismatches;
    }
    Map<String, Object> actual = (Map<String, Object>) rawActual;
    Map<String, Object> expected = new LinkedHashMap<>();
    applySpecToChoreoConfig(expected, spec);
    collectMismatches("config", actual, expected, mismatches);
    return mismatches;
  }

  private static void applySpecToChoreoConfig(
      Map<String, Object> config, YaplRobotPhysicalSpec spec) {
    config.put("frontLeft", xyExpr(spec.flModuleX(), spec.flModuleY()));
    config.put("backLeft", xyExpr(spec.blModuleX(), spec.blModuleY()));
    config.put("mass", expr(spec.robotMassKg(), "kg"));
    config.put("inertia", expr(spec.robotMoiKgM2(), "kg * m^2"));
    config.put("gearing", expr(spec.driveGearing(), ""));
    config.put("radius", expr(spec.driveWheelRadiusMeters(), "m"));
    config.put("vmax", expr(spec.motorMaxAngularVelocityRadPerSec(), "rad / s"));
    config.put("tmax", expr(spec.motorMaxTorqueNm(), "N * m"));
    config.put("cof", spec.wheelCof());

    Map<String, Object> bumper = new LinkedHashMap<>();
    bumper.put("front", expr(spec.choreoBumperFrontMeters(), "m"));
    bumper.put("back", expr(spec.choreoBumperBackMeters(), "m"));
    bumper.put("side", expr(spec.choreoBumperSideMeters(), "m"));
    config.put("bumper", bumper);
  }

  private static Map<String, Object> xyExpr(double xMeters, double yMeters) {
    Map<String, Object> xy = new LinkedHashMap<>();
    xy.put("x", expr(xMeters, "m"));
    xy.put("y", expr(yMeters, "m"));
    return xy;
  }

  private static Map<String, Object> expr(double val, String unitSuffix) {
    Map<String, Object> obj = new LinkedHashMap<>();
    String formatted = formatDecimal(val);
    obj.put("exp", unitSuffix.isEmpty() ? formatted : formatted + " " + unitSuffix);
    obj.put("val", val);
    return obj;
  }

  private static String formatDecimal(double val) {
    if (val == Math.rint(val) && Math.abs(val) < 1e12) {
      return String.format(Locale.ROOT, "%.1f", val);
    }
    return String.format(Locale.ROOT, "%.6f", val).replaceAll("0+$", "").replaceAll("\\.$", ".0");
  }

  @SuppressWarnings("unchecked")
  private static void collectMismatches(
      String prefix,
      Map<String, Object> actual,
      Map<String, Object> expected,
      List<String> mismatches) {
    for (Map.Entry<String, Object> entry : expected.entrySet()) {
      String key = entry.getKey();
      String path = prefix + "." + key;
      if (!actual.containsKey(key)) {
        mismatches.add("missing Choreo key '" + path + "'");
        continue;
      }
      Object aVal = actual.get(key);
      Object eVal = entry.getValue();
      if (eVal instanceof Map<?, ?> eMap) {
        if (!(aVal instanceof Map<?, ?> aMap)) {
          mismatches.add("Choreo '" + path + "' is not an object");
          continue;
        }
        Map<String, Object> aTyped = (Map<String, Object>) aMap;
        Map<String, Object> eTyped = (Map<String, Object>) eMap;
        if (eTyped.containsKey("val") && eTyped.size() == 2) {
          if (!(aTyped.get("val") instanceof Number aNum)
              || !(eTyped.get("val") instanceof Number eNum)) {
            mismatches.add("Choreo '" + path + ".val' is not numeric");
          } else if (Math.abs(aNum.doubleValue() - eNum.doubleValue()) > NUMERIC_TOLERANCE) {
            mismatches.add(
                "Choreo '"
                    + path
                    + "'="
                    + aNum.doubleValue()
                    + " (expected "
                    + eNum.doubleValue()
                    + ")");
          }
        } else {
          collectMismatches(path, aTyped, eTyped, mismatches);
        }
      } else if (eVal instanceof Number eNum) {
        if (!(aVal instanceof Number aNum)) {
          mismatches.add("Choreo '" + path + "' is not numeric");
        } else if (Math.abs(aNum.doubleValue() - eNum.doubleValue()) > NUMERIC_TOLERANCE) {
          mismatches.add(
              "Choreo '"
                  + path
                  + "'="
                  + aNum.doubleValue()
                  + " (expected "
                  + eNum.doubleValue()
                  + ")");
        }
      } else if (!Objects.equals(aVal, eVal)) {
        mismatches.add("Choreo '" + path + "'=" + aVal + " (expected " + eVal + ")");
      }
    }
  }
}
