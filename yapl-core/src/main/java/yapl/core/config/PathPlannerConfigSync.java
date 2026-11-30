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
import java.util.Map;
import java.util.Objects;
import yapl.core.nav.NavGrid;

/**
 * Read-modify-write synchronizer for PathPlanner {@code deploy/pathplanner/settings.json} and
 * {@code navgrid.json} derived from a {@link YaplRobotPhysicalSpec} or resolved {@link
 * YaplLibraryConfig} and {@link NavGrid}.
 *
 * <p>Preserves user-managed keys such as {@code pathFolders}, {@code autoFolders}, and {@code
 * robotFeatures} when merging into an existing {@code settings.json}.
 */
public final class PathPlannerConfigSync {

  private static final double NUMERIC_TOLERANCE = 1e-6;

  private PathPlannerConfigSync() {}

  /**
   * Merges {@code spec} into an existing PathPlanner {@code settings.json} string (or creates a new
   * JSON document when {@code existingSettingsJson} is null or blank).
   */
  public static String mergeSettingsJson(String existingSettingsJson, YaplRobotPhysicalSpec spec) {
    Objects.requireNonNull(spec, "spec must not be null");
    Map<String, Object> root = SimpleJsonCodec.parseObject(existingSettingsJson);
    applySpecToSettingsMap(root, spec);
    return SimpleJsonCodec.toPrettyJson(root);
  }

  /**
   * Merges a resolved {@link YaplLibraryConfig} (including physical fields plus default linear and
   * angular velocity/acceleration limits and nominal voltage) into {@code settings.json}.
   */
  public static String mergeSettingsJson(String existingSettingsJson, YaplLibraryConfig config) {
    Objects.requireNonNull(config, "config must not be null");
    Map<String, Object> root = SimpleJsonCodec.parseObject(existingSettingsJson);
    applyLibraryConfigToSettingsMap(root, config);
    return SimpleJsonCodec.toPrettyJson(root);
  }

  /** Performs an in-place read-modify-write update of PathPlanner {@code settings.json}. */
  public static void syncSettingsFile(Path settingsPath, YaplRobotPhysicalSpec spec)
      throws IOException {
    Objects.requireNonNull(settingsPath, "settingsPath must not be null");
    String existing =
        Files.exists(settingsPath) ? Files.readString(settingsPath, StandardCharsets.UTF_8) : null;
    String merged = mergeSettingsJson(existing, spec);
    Path parent = settingsPath.getParent();
    if (parent != null) {
      Files.createDirectories(parent);
    }
    Files.writeString(settingsPath, merged, StandardCharsets.UTF_8);
  }

  /**
   * Performs an in-place read-modify-write update of PathPlanner {@code settings.json} using a
   * resolved {@link YaplLibraryConfig}.
   */
  public static void syncSettingsFile(Path settingsPath, YaplLibraryConfig config)
      throws IOException {
    Objects.requireNonNull(settingsPath, "settingsPath must not be null");
    String existing =
        Files.exists(settingsPath) ? Files.readString(settingsPath, StandardCharsets.UTF_8) : null;
    String merged = mergeSettingsJson(existing, config);
    Path parent = settingsPath.getParent();
    if (parent != null) {
      Files.createDirectories(parent);
    }
    Files.writeString(settingsPath, merged, StandardCharsets.UTF_8);
  }

  /** Checks whether {@code existingSettingsJson} matches {@code spec}. */
  public static boolean isSettingsInSync(String existingSettingsJson, YaplRobotPhysicalSpec spec) {
    Objects.requireNonNull(spec, "spec must not be null");
    if (existingSettingsJson == null || existingSettingsJson.isBlank()) {
      return false;
    }
    Map<String, Object> actual = SimpleJsonCodec.parseObject(existingSettingsJson);
    Map<String, Object> expected = new LinkedHashMap<>();
    applySpecToSettingsMap(expected, spec);
    return findMapMismatches(actual, expected).isEmpty();
  }

  /** Checks whether {@code existingSettingsJson} matches a resolved {@link YaplLibraryConfig}. */
  public static boolean isSettingsInSync(String existingSettingsJson, YaplLibraryConfig config) {
    return findSettingsMismatches(existingSettingsJson, config).isEmpty();
  }

  /** Returns field-level mismatch descriptions for PathPlanner {@code settings.json}. */
  public static List<String> findSettingsMismatches(
      String existingSettingsJson, YaplLibraryConfig config) {
    Objects.requireNonNull(config, "config must not be null");
    if (existingSettingsJson == null || existingSettingsJson.isBlank()) {
      return List.of("PathPlanner settings.json is empty");
    }
    Map<String, Object> actual = SimpleJsonCodec.parseObject(existingSettingsJson);
    Map<String, Object> expected = new LinkedHashMap<>();
    applyLibraryConfigToSettingsMap(expected, config);
    return findMapMismatches(actual, expected);
  }

  /**
   * Exports a {@link NavGrid}'s static obstacle occupancy grid to PathPlanner's {@code
   * navgrid.json} format ({@code field_size}, {@code nodeSizeMeters}, {@code grid}).
   */
  public static String exportNavGridJson(NavGrid navGrid) {
    Objects.requireNonNull(navGrid, "navGrid must not be null");
    Map<String, Object> root = new LinkedHashMap<>();
    Map<String, Object> fieldSize = new LinkedHashMap<>();
    fieldSize.put("x", navGrid.getFieldLengthMeters());
    fieldSize.put("y", navGrid.getFieldWidthMeters());
    root.put("field_size", fieldSize);
    root.put("nodeSizeMeters", navGrid.getCellSizeMeters());

    List<Object> rows = new ArrayList<>(navGrid.getRows());
    for (int r = 0; r < navGrid.getRows(); r++) {
      List<Object> row = new ArrayList<>(navGrid.getCols());
      for (int c = 0; c < navGrid.getCols(); c++) {
        row.add(navGrid.isStaticBlocked(c, r));
      }
      rows.add(row);
    }
    root.put("grid", rows);
    return SimpleJsonCodec.toPrettyJson(root);
  }

  private static void applyLibraryConfigToSettingsMap(
      Map<String, Object> root, YaplLibraryConfig config) {
    applySpecToSettingsMap(root, config.physicalSpec());
    YaplMotionProfile m = config.motionProfile();
    root.put("defaultMaxVel", m.maxLinearVelocityMps());
    root.put("defaultMaxAccel", m.maxLinearAccelerationMps2());
    root.put("defaultMaxAngVel", m.maxAngularVelocityDegPerSec());
    root.put("defaultMaxAngAccel", m.maxAngularAccelerationDegPerSec2());
    root.put("defaultNominalVoltage", m.nominalVoltage());
  }

  private static void applySpecToSettingsMap(Map<String, Object> root, YaplRobotPhysicalSpec spec) {
    root.put("holonomicMode", spec.holonomicMode());
    root.put("robotWidth", spec.robotWidthMeters());
    root.put("robotLength", spec.robotLengthMeters());
    root.put("bumperOffsetX", spec.bumperOffsetXMeters());
    root.put("bumperOffsetY", spec.bumperOffsetYMeters());
    root.put("robotMass", spec.robotMassKg());
    root.put("robotMOI", spec.robotMoiKgM2());
    root.put("driveWheelRadius", spec.driveWheelRadiusMeters());
    root.put("driveGearing", spec.driveGearing());
    root.put("maxDriveSpeed", spec.maxDriveSpeedMps());
    root.put("wheelCOF", spec.wheelCof());
    root.put("driveMotorType", spec.driveMotorType());
    root.put("driveCurrentLimit", spec.driveCurrentLimitAmps());
    root.put("flModuleX", spec.flModuleX());
    root.put("flModuleY", spec.flModuleY());
    root.put("frModuleX", spec.frModuleX());
    root.put("frModuleY", spec.frModuleY());
    root.put("blModuleX", spec.blModuleX());
    root.put("blModuleY", spec.blModuleY());
    root.put("brModuleX", spec.brModuleX());
    root.put("brModuleY", spec.brModuleY());
    root.put("defaultMaxAngVel", spec.defaultMaxAngVelDegPerSec());
    root.put("defaultMaxAngAccel", spec.defaultMaxAngAccelDegPerSec2());
  }

  private static List<String> findMapMismatches(
      Map<String, Object> actual, Map<String, Object> expected) {
    List<String> mismatches = new ArrayList<>();
    for (Map.Entry<String, Object> entry : expected.entrySet()) {
      String key = entry.getKey();
      if (!actual.containsKey(key)) {
        mismatches.add("missing PathPlanner key '" + key + "' (expected " + entry.getValue() + ")");
      } else if (!valuesMatch(actual.get(key), entry.getValue())) {
        mismatches.add(
            "PathPlanner '"
                + key
                + "'="
                + actual.get(key)
                + " (expected "
                + entry.getValue()
                + ")");
      }
    }
    return mismatches;
  }

  private static boolean valuesMatch(Object a, Object b) {
    if (a instanceof Number na && b instanceof Number nb) {
      return Math.abs(na.doubleValue() - nb.doubleValue()) <= NUMERIC_TOLERANCE;
    }
    return Objects.equals(a, b);
  }
}
