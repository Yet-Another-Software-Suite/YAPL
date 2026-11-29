// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;

/**
 * Read-modify-write synchronizer for Choreo {@code .chor} project files derived from a single
 * {@link YaplRobotPhysicalSpec}.
 *
 * <p>Wraps every numeric robot parameter in Choreo's {@code {"exp": "...", "val": <SI double>}}
 * expression schema, enforces left-right module symmetry, and preserves user-managed {@code
 * variables}, {@code generationFeatures}, and {@code codegen} blocks.
 */
public final class ChoreoConfigSync {

  private static final double NUMERIC_TOLERANCE = 1e-6;

  private ChoreoConfigSync() {}

  /**
   * Merges {@code spec} into an existing Choreo {@code .chor} JSON string (or creates a new Choreo
   * project skeleton when {@code existingChorJson} is null or blank).
   *
   * @param existingChorJson existing {@code .chor} content, or null/blank
   * @param spec canonical physical robot specification (must be left-right symmetric)
   * @return merged {@code .chor} JSON content
   * @throws IllegalArgumentException if {@code spec} is not left-right symmetric
   */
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

  /**
   * Performs an in-place read-modify-write update of a Choreo {@code .chor} file.
   *
   * @param chorPath target {@code .chor} file path
   * @param spec canonical physical robot specification
   * @throws IOException if reading or writing fails
   */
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

  /**
   * Checks whether an existing {@code .chor} JSON document's {@code config} block matches {@code
   * spec} across all synchronized physical parameters, suitable for a CI drift guard task.
   *
   * @param existingChorJson existing {@code .chor} content
   * @param spec canonical physical robot specification
   * @return true if all synchronized Choreo {@code config} values match within tolerance
   */
  @SuppressWarnings("unchecked")
  public static boolean isChorInSync(String existingChorJson, YaplRobotPhysicalSpec spec) {
    Objects.requireNonNull(spec, "spec must not be null");
    if (!spec.isLeftRightSymmetric() || existingChorJson == null || existingChorJson.isBlank()) {
      return false;
    }
    Map<String, Object> root = SimpleJsonCodec.parseObject(existingChorJson);
    if (!(root.get("config") instanceof Map<?, ?> rawActual)) {
      return false;
    }
    Map<String, Object> actual = (Map<String, Object>) rawActual;
    Map<String, Object> expected = new LinkedHashMap<>();
    applySpecToChoreoConfig(expected, spec);
    return mapsMatch(actual, expected);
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
  private static boolean mapsMatch(Map<String, Object> actual, Map<String, Object> expected) {
    for (Map.Entry<String, Object> entry : expected.entrySet()) {
      String key = entry.getKey();
      if (!actual.containsKey(key)) {
        return false;
      }
      Object aVal = actual.get(key);
      Object eVal = entry.getValue();
      if (eVal instanceof Map<?, ?> eMap) {
        if (!(aVal instanceof Map<?, ?> aMap)) {
          return false;
        }
        Map<String, Object> aTyped = (Map<String, Object>) aMap;
        Map<String, Object> eTyped = (Map<String, Object>) eMap;
        if (eTyped.containsKey("val") && eTyped.size() == 2) {
          if (!(aTyped.get("val") instanceof Number aNum)
              || !(eTyped.get("val") instanceof Number eNum)) {
            return false;
          }
          if (Math.abs(aNum.doubleValue() - eNum.doubleValue()) > NUMERIC_TOLERANCE) {
            return false;
          }
        } else if (!mapsMatch(aTyped, eTyped)) {
          return false;
        }
      } else if (eVal instanceof Number eNum) {
        if (!(aVal instanceof Number aNum)) {
          return false;
        }
        if (Math.abs(aNum.doubleValue() - eNum.doubleValue()) > NUMERIC_TOLERANCE) {
          return false;
        }
      } else if (!Objects.equals(aVal, eVal)) {
        return false;
      }
    }
    return true;
  }
}
