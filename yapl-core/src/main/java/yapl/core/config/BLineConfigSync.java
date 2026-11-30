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

/**
 * Read-modify-write synchronizer for BLine GUI deploy files: {@code deploy/autos/config.json} (the
 * seven {@code kinematic_constraints} runtime defaults) and {@code deploy/autos/project.json}
 * (robot bumper length and width when present).
 *
 * <p>Preserves all user-managed BLine Web metadata such as Path Groups, linked elements,
 * protrusions, and generator settings.
 */
public final class BLineConfigSync {

  private static final double NUMERIC_TOLERANCE = 1e-6;

  private static final String KEY_KINEMATIC_CONSTRAINTS = "kinematic_constraints";
  private static final String KEY_MAX_VEL = "default_max_velocity_meters_per_sec";
  private static final String KEY_MAX_ACCEL = "default_max_acceleration_meters_per_sec2";
  private static final String KEY_MAX_ANG_VEL = "default_max_velocity_deg_per_sec";
  private static final String KEY_MAX_ANG_ACCEL = "default_max_acceleration_deg_per_sec2";
  private static final String KEY_END_TRANS_TOL = "default_end_translation_tolerance_meters";
  private static final String KEY_END_ROT_TOL = "default_end_rotation_tolerance_deg";
  private static final String KEY_HANDOFF_RADIUS = "default_intermediate_handoff_radius_meters";

  private BLineConfigSync() {}

  /**
   * Merges the resolved BLine {@link YaplLibraryConfig} into an existing {@code autos/config.json}
   * string (or creates a new nested {@code kinematic_constraints} document when null or blank).
   *
   * <p>Supports both BLine Web's nested {@code kinematic_constraints} object and flat top-level
   * keys, preserving the existing file's structure.
   */
  @SuppressWarnings("unchecked")
  public static String mergeConfigJson(String existingConfigJson, YaplLibraryConfig config) {
    Objects.requireNonNull(config, "config must not be null");
    Map<String, Object> root = SimpleJsonCodec.parseObject(existingConfigJson);
    boolean useFlat =
        !root.isEmpty()
            && !root.containsKey(KEY_KINEMATIC_CONSTRAINTS)
            && (root.containsKey(KEY_MAX_VEL) || root.containsKey(KEY_MAX_ACCEL));

    if (useFlat) {
      applyMotionProfile(root, config.motionProfile());
    } else {
      Map<String, Object> constraints =
          root.get(KEY_KINEMATIC_CONSTRAINTS) instanceof Map<?, ?> existing
              ? (Map<String, Object>) existing
              : new LinkedHashMap<>();
      applyMotionProfile(constraints, config.motionProfile());
      root.put(KEY_KINEMATIC_CONSTRAINTS, constraints);
    }
    return SimpleJsonCodec.toPrettyJson(root);
  }

  /** Performs an in-place read-modify-write update of {@code autos/config.json}. */
  public static void syncConfigFile(Path configPath, YaplLibraryConfig config) throws IOException {
    Objects.requireNonNull(configPath, "configPath must not be null");
    String existing =
        Files.exists(configPath) ? Files.readString(configPath, StandardCharsets.UTF_8) : null;
    String merged = mergeConfigJson(existing, config);
    Path parent = configPath.getParent();
    if (parent != null) {
      Files.createDirectories(parent);
    }
    Files.writeString(configPath, merged, StandardCharsets.UTF_8);
  }

  /** Returns true when every BLine runtime default in {@code existingConfigJson} matches. */
  public static boolean isConfigInSync(String existingConfigJson, YaplLibraryConfig config) {
    return findConfigMismatches(existingConfigJson, config).isEmpty();
  }

  /** Returns field-level mismatch descriptions for {@code autos/config.json}. */
  @SuppressWarnings("unchecked")
  public static List<String> findConfigMismatches(
      String existingConfigJson, YaplLibraryConfig config) {
    Objects.requireNonNull(config, "config must not be null");
    List<String> mismatches = new ArrayList<>();
    if (existingConfigJson == null || existingConfigJson.isBlank()) {
      mismatches.add("BLine config.json is empty");
      return mismatches;
    }
    Map<String, Object> root = SimpleJsonCodec.parseObject(existingConfigJson);
    Map<String, Object> actual =
        root.get(KEY_KINEMATIC_CONSTRAINTS) instanceof Map<?, ?> nested
            ? (Map<String, Object>) nested
            : root;
    Map<String, Object> expected = new LinkedHashMap<>();
    applyMotionProfile(expected, config.motionProfile());
    for (Map.Entry<String, Object> entry : expected.entrySet()) {
      String key = entry.getKey();
      double exp = ((Number) entry.getValue()).doubleValue();
      Object raw = actual.get(key);
      if (!(raw instanceof Number num)) {
        mismatches.add("missing BLine config key '" + key + "' (expected " + exp + ")");
      } else if (Math.abs(num.doubleValue() - exp) > NUMERIC_TOLERANCE) {
        mismatches.add(
            "BLine config '" + key + "'=" + num.doubleValue() + " (expected " + exp + ")");
      }
    }
    return mismatches;
  }

  /**
   * Merges robot bumper length and width from {@code config} into an existing BLine Web {@code
   * autos/project.json} while preserving Path Groups, linked elements, protrusions, and generator
   * settings.
   */
  @SuppressWarnings("unchecked")
  public static String mergeProjectJson(String existingProjectJson, YaplLibraryConfig config) {
    Objects.requireNonNull(config, "config must not be null");
    Map<String, Object> root = SimpleJsonCodec.parseObject(existingProjectJson);
    YaplRobotPhysicalSpec spec = config.physicalSpec();
    Map<String, Object> target = resolveRobotDimensionContainer(root, true);
    String lengthKey = detectLengthKey(target);
    String widthKey = detectWidthKey(target);
    target.put(lengthKey, spec.robotLengthMeters());
    target.put(widthKey, spec.robotWidthMeters());
    return SimpleJsonCodec.toPrettyJson(root);
  }

  /** Performs an in-place read-modify-write update of {@code autos/project.json}. */
  public static void syncProjectFile(Path projectPath, YaplLibraryConfig config)
      throws IOException {
    Objects.requireNonNull(projectPath, "projectPath must not be null");
    String existing =
        Files.exists(projectPath) ? Files.readString(projectPath, StandardCharsets.UTF_8) : null;
    String merged = mergeProjectJson(existing, config);
    Path parent = projectPath.getParent();
    if (parent != null) {
      Files.createDirectories(parent);
    }
    Files.writeString(projectPath, merged, StandardCharsets.UTF_8);
  }

  /** Returns true when robot bumper length and width in {@code existingProjectJson} match. */
  public static boolean isProjectInSync(String existingProjectJson, YaplLibraryConfig config) {
    return findProjectMismatches(existingProjectJson, config).isEmpty();
  }

  /** Returns field-level bumper length/width mismatch descriptions for {@code project.json}. */
  public static List<String> findProjectMismatches(
      String existingProjectJson, YaplLibraryConfig config) {
    Objects.requireNonNull(config, "config must not be null");
    List<String> mismatches = new ArrayList<>();
    if (existingProjectJson == null || existingProjectJson.isBlank()) {
      mismatches.add("BLine project.json is empty");
      return mismatches;
    }
    Map<String, Object> root = SimpleJsonCodec.parseObject(existingProjectJson);
    Map<String, Object> container = resolveRobotDimensionContainer(root, false);
    if (container == null) {
      mismatches.add("BLine project.json is missing robot bumper length/width settings");
      return mismatches;
    }
    YaplRobotPhysicalSpec spec = config.physicalSpec();
    String lengthKey = detectLengthKey(container);
    String widthKey = detectWidthKey(container);
    checkNumericField(container, lengthKey, spec.robotLengthMeters(), "BLine project", mismatches);
    checkNumericField(container, widthKey, spec.robotWidthMeters(), "BLine project", mismatches);
    return mismatches;
  }

  private static void applyMotionProfile(Map<String, Object> map, YaplMotionProfile profile) {
    map.put(KEY_MAX_VEL, profile.maxLinearVelocityMps());
    map.put(KEY_MAX_ACCEL, profile.maxLinearAccelerationMps2());
    map.put(KEY_MAX_ANG_VEL, profile.maxAngularVelocityDegPerSec());
    map.put(KEY_MAX_ANG_ACCEL, profile.maxAngularAccelerationDegPerSec2());
    map.put(KEY_END_TRANS_TOL, profile.endTranslationToleranceMeters());
    map.put(KEY_END_ROT_TOL, profile.endRotationToleranceDeg());
    map.put(KEY_HANDOFF_RADIUS, profile.intermediateHandoffRadiusMeters());
  }

  @SuppressWarnings("unchecked")
  private static Map<String, Object> resolveRobotDimensionContainer(
      Map<String, Object> root, boolean createIfMissing) {
    if (root.get("robot") instanceof Map<?, ?> robotMap) {
      return (Map<String, Object>) robotMap;
    }
    if (root.get("robot_settings") instanceof Map<?, ?> rsMap) {
      return (Map<String, Object>) rsMap;
    }
    if (root.get("robotSettings") instanceof Map<?, ?> rsCamelMap) {
      return (Map<String, Object>) rsCamelMap;
    }
    if (hasAnyDimensionKey(root)) {
      return root;
    }
    if (!createIfMissing) {
      return null;
    }
    Map<String, Object> created = new LinkedHashMap<>();
    root.put("robot", created);
    return created;
  }

  private static boolean hasAnyDimensionKey(Map<String, Object> map) {
    return map.containsKey("robot_length_meters")
        || map.containsKey("robotLengthMeters")
        || map.containsKey("robotLength")
        || map.containsKey("length_meters")
        || map.containsKey("length");
  }

  private static String detectLengthKey(Map<String, Object> map) {
    for (String key :
        List.of(
            "robot_length_meters",
            "robotLengthMeters",
            "robotLength",
            "length_meters",
            "length")) {
      if (map.containsKey(key)) {
        return key;
      }
    }
    return "robot_length_meters";
  }

  private static String detectWidthKey(Map<String, Object> map) {
    for (String key :
        List.of("robot_width_meters", "robotWidthMeters", "robotWidth", "width_meters", "width")) {
      if (map.containsKey(key)) {
        return key;
      }
    }
    return "robot_width_meters";
  }

  private static void checkNumericField(
      Map<String, Object> map,
      String key,
      double expected,
      String label,
      List<String> mismatches) {
    Object raw = map.get(key);
    if (!(raw instanceof Number num)) {
      mismatches.add("missing " + label + " key '" + key + "' (expected " + expected + ")");
    } else if (Math.abs(num.doubleValue() - expected) > NUMERIC_TOLERANCE) {
      mismatches.add(
          label + " '" + key + "'=" + num.doubleValue() + " (expected " + expected + ")");
    }
  }
}
