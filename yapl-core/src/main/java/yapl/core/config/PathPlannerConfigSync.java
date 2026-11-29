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
 * {@code navgrid.json} derived from a single {@link YaplRobotPhysicalSpec} and {@link NavGrid}.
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
   *
   * @param existingSettingsJson existing {@code settings.json} content, or null/blank
   * @param spec canonical physical robot specification
   * @return merged PathPlanner {@code settings.json} content
   */
  public static String mergeSettingsJson(String existingSettingsJson, YaplRobotPhysicalSpec spec) {
    Objects.requireNonNull(spec, "spec must not be null");
    Map<String, Object> root = SimpleJsonCodec.parseObject(existingSettingsJson);
    applySpecToSettingsMap(root, spec);
    return SimpleJsonCodec.toPrettyJson(root);
  }

  /**
   * Performs an in-place read-modify-write update of a PathPlanner {@code settings.json} file.
   *
   * @param settingsPath target {@code settings.json} file path
   * @param spec canonical physical robot specification
   * @throws IOException if reading or writing fails
   */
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
   * Checks whether an existing {@code settings.json} matches {@code spec} across all synchronized
   * physical parameters, suitable for a CI drift guard task.
   *
   * @param existingSettingsJson existing {@code settings.json} content
   * @param spec canonical physical robot specification
   * @return true if all synchronized physical keys match within tolerance
   */
  public static boolean isSettingsInSync(String existingSettingsJson, YaplRobotPhysicalSpec spec) {
    Objects.requireNonNull(spec, "spec must not be null");
    if (existingSettingsJson == null || existingSettingsJson.isBlank()) {
      return false;
    }
    Map<String, Object> actual = SimpleJsonCodec.parseObject(existingSettingsJson);
    Map<String, Object> expected = new LinkedHashMap<>();
    applySpecToSettingsMap(expected, spec);
    for (Map.Entry<String, Object> entry : expected.entrySet()) {
      if (!actual.containsKey(entry.getKey())) {
        return false;
      }
      if (!valuesMatch(actual.get(entry.getKey()), entry.getValue())) {
        return false;
      }
    }
    return true;
  }

  /**
   * Exports a {@link NavGrid}'s static obstacle occupancy grid to PathPlanner's {@code
   * navgrid.json} format ({@code field_size}, {@code nodeSizeMeters}, {@code grid}).
   *
   * @param navGrid source navigation grid
   * @return serialized {@code navgrid.json} content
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

  private static void applySpecToSettingsMap(
      Map<String, Object> root, YaplRobotPhysicalSpec spec) {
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

  private static boolean valuesMatch(Object a, Object b) {
    if (a instanceof Number na && b instanceof Number nb) {
      return Math.abs(na.doubleValue() - nb.doubleValue()) <= NUMERIC_TOLERANCE;
    }
    return Objects.equals(a, b);
  }
}
