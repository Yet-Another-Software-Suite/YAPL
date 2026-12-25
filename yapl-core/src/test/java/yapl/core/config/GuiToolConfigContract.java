// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import java.math.BigDecimal;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * How the numbers in {@link PathingConfig} appear in the project files of PathPlanner and Choreo.
 *
 * <p>YAPL itself does not read or write these files, so this class exists only for {@link
 * CheckYaplConfigSyncTest}. The two tools use different conventions:
 *
 * <ul>
 *   <li>PathPlanner {@code settings.json}: plain numbers, the <b>full</b> bumper size, all four
 *       modules, and angular limits in <b>degrees</b>.
 *   <li>Choreo {@code .chor}: {@code {"exp", "val"}} objects, the distance from the robot center to
 *       <b>each</b> bumper, only the two left modules, and the speed of the <b>motor shaft</b> in
 *       radians per second.
 * </ul>
 *
 * <p>The keys come from {@code RobotConfig.fromGUISettings()} and {@code prefs.dart} in PathPlanner,
 * and from {@code project.rs} in Choreo (project version 2).
 */
final class GuiToolConfigContract {
  private static final double RELATIVE_TOLERANCE = 1e-9;

  private GuiToolConfigContract() {}

  /** Writes the values of {@code config} into {@code settings.json} and keeps all other keys. */
  static String mergePathPlannerSettings(String existingJson, PathingConfig config) {
    requireSwerve(config.physicalSpec());
    Map<String, Object> root = SimpleJsonCodec.parseObject(existingJson);
    root.putAll(pathPlannerKeys(config));
    return SimpleJsonCodec.toPrettyJson(root);
  }

  /**
   * Writes the values of {@code spec} into a Choreo project and keeps all other keys.
   *
   * @throws IllegalArgumentException if Choreo cannot describe the robot, or if there is no project
   *     to change
   */
  static String mergeChoreoProject(String existingJson, RobotPhysicalSpec spec) {
    requireChoreoCanDescribe(spec);
    Map<String, Object> root = SimpleJsonCodec.parseObject(existingJson);
    if (!(root.get("config") instanceof Map<?, ?>)) {
      throw new IllegalArgumentException("Create the project in Choreo first: 'config' is missing");
    }
    Map<String, Object> robot = object(root, "config");
    robot.putAll(choreoKeys(spec));
    return SimpleJsonCodec.toPrettyJson(root);
  }

  /** Lists every key of {@code settings.json} that does not match {@code config}. */
  static List<String> pathPlannerDrift(String json, PathingConfig config) {
    requireSwerve(config.physicalSpec());
    List<String> drift = new ArrayList<>();
    collectDrift("", pathPlannerKeys(config), SimpleJsonCodec.parseObject(json), drift);
    return drift;
  }

  /** Lists every key of the Choreo project that does not match {@code spec}. */
  static List<String> choreoDrift(String json, RobotPhysicalSpec spec) {
    requireChoreoCanDescribe(spec);
    List<String> drift = new ArrayList<>();
    Map<String, Object> expected = Map.of("config", choreoKeys(spec));
    collectDrift("", expected, SimpleJsonCodec.parseObject(json), drift);
    return drift;
  }

  /** Reads both files back. Only Choreo knows the motor shaft limits. */
  static PathingConfig readBoth(String settingsJson, String choreoJson) {
    Map<String, Object> settings = SimpleJsonCodec.parseObject(settingsJson);
    Map<String, Object> robot = object(SimpleJsonCodec.parseObject(choreoJson), "config");
    Map<String, Object> bumper = object(robot, "bumper");
    double front = expr(bumper, "front");
    double back = expr(bumper, "back");
    return PathingConfig.builder()
        .holonomicMode((Boolean) settings.get("holonomicMode"))
        .robotMassKg(expr(robot, "mass"))
        .robotMoiKgM2(expr(robot, "inertia"))
        .driveWheelRadiusMeters(expr(robot, "radius"))
        .driveGearing(expr(robot, "gearing"))
        .wheelCof(expr(robot, "cof"))
        .motorMaxAngularVelocityRadPerSec(expr(robot, "vmax"))
        .motorMaxTorqueNm(expr(robot, "tmax"))
        .bumperSizeMeters(front + back, 2.0 * expr(bumper, "side"))
        .bumperOffsetMeters(0.5 * (front - back), number(settings, "bumperOffsetY"))
        .moduleLocations(
            number(settings, "flModuleX"),
            number(settings, "flModuleY"),
            number(settings, "frModuleX"),
            number(settings, "frModuleY"),
            number(settings, "blModuleX"),
            number(settings, "blModuleY"),
            number(settings, "brModuleX"),
            number(settings, "brModuleY"))
        .maxDriveSpeedMps(number(settings, "maxDriveSpeed"))
        .driveMotorType((String) settings.get("driveMotorType"))
        .driveCurrentLimitAmps(number(settings, "driveCurrentLimit"))
        .maxLinearVelocityMps(number(settings, "defaultMaxVel"))
        .maxLinearAccelerationMps2(number(settings, "defaultMaxAccel"))
        .maxAngularVelocityDegPerSec(number(settings, "defaultMaxAngVel"))
        .maxAngularAccelerationDegPerSec2(number(settings, "defaultMaxAngAccel"))
        .nominalVoltage(number(settings, "defaultNominalVoltage"))
        .build();
  }

  private static Map<String, Object> pathPlannerKeys(PathingConfig config) {
    RobotPhysicalSpec spec = config.physicalSpec();
    MotionProfile motion = config.motionProfile();
    Map<String, Object> keys = new LinkedHashMap<>();
    keys.put("robotWidth", spec.robotWidthMeters());
    keys.put("robotLength", spec.robotLengthMeters());
    keys.put("holonomicMode", spec.holonomicMode());
    keys.put("defaultMaxVel", motion.maxLinearVelocityMps());
    keys.put("defaultMaxAccel", motion.maxLinearAccelerationMps2());
    keys.put("defaultMaxAngVel", motion.maxAngularVelocityDegPerSec());
    keys.put("defaultMaxAngAccel", motion.maxAngularAccelerationDegPerSec2());
    keys.put("defaultNominalVoltage", motion.nominalVoltage());
    keys.put("robotMass", spec.robotMassKg());
    keys.put("robotMOI", spec.robotMoiKgM2());
    keys.put("driveWheelRadius", spec.driveWheelRadiusMeters());
    keys.put("driveGearing", spec.driveGearing());
    keys.put("maxDriveSpeed", spec.maxDriveSpeedMps());
    keys.put("driveMotorType", spec.driveMotorType());
    keys.put("driveCurrentLimit", spec.driveCurrentLimitAmps());
    keys.put("wheelCOF", spec.wheelCof());
    keys.put("flModuleX", spec.flModuleX());
    keys.put("flModuleY", spec.flModuleY());
    keys.put("frModuleX", spec.frModuleX());
    keys.put("frModuleY", spec.frModuleY());
    keys.put("blModuleX", spec.blModuleX());
    keys.put("blModuleY", spec.blModuleY());
    keys.put("brModuleX", spec.brModuleX());
    keys.put("brModuleY", spec.brModuleY());
    keys.put("bumperOffsetX", spec.bumperOffsetXMeters());
    keys.put("bumperOffsetY", spec.bumperOffsetYMeters());
    return keys;
  }

  private static Map<String, Object> choreoKeys(RobotPhysicalSpec spec) {
    Map<String, Object> bumper = new LinkedHashMap<>();
    bumper.put("front", expression(spec.externalBumperFrontMeters(), "m"));
    bumper.put("side", expression(spec.externalBumperSideMeters(), "m"));
    bumper.put("back", expression(spec.externalBumperBackMeters(), "m"));

    Map<String, Object> keys = new LinkedHashMap<>();
    keys.put("frontLeft", position(spec.flModuleX(), spec.flModuleY()));
    keys.put("backLeft", position(spec.blModuleX(), spec.blModuleY()));
    keys.put("mass", expression(spec.robotMassKg(), "kg"));
    keys.put("inertia", expression(spec.robotMoiKgM2(), "kg m ^ 2"));
    keys.put("gearing", expression(spec.driveGearing(), ""));
    keys.put("radius", expression(spec.driveWheelRadiusMeters(), "m"));
    keys.put("vmax", expression(spec.motorMaxAngularVelocityRadPerSec(), "rad / s"));
    keys.put("tmax", expression(spec.motorMaxTorqueNm(), "N * m"));
    keys.put("cof", expression(spec.wheelCof(), ""));
    keys.put("bumper", bumper);
    return keys;
  }

  private static Map<String, Object> position(double xMeters, double yMeters) {
    Map<String, Object> position = new LinkedHashMap<>();
    position.put("x", expression(xMeters, "m"));
    position.put("y", expression(yMeters, "m"));
    return position;
  }

  /** Choreo recomputes {@code val} from {@code exp}, so {@code exp} needs every digit. */
  private static Map<String, Object> expression(double value, String unit) {
    String digits = new BigDecimal(Double.toString(value)).toPlainString();
    Map<String, Object> expression = new LinkedHashMap<>();
    expression.put("exp", unit.isEmpty() ? digits : digits + " " + unit);
    expression.put("val", value);
    return expression;
  }

  private static void requireSwerve(RobotPhysicalSpec spec) {
    if (!spec.holonomicMode()) {
      throw new IllegalArgumentException("Only swerve robots are covered");
    }
  }

  private static void requireChoreoCanDescribe(RobotPhysicalSpec spec) {
    requireSwerve(spec);
    if (!spec.isLeftRightSymmetric()) {
      throw new IllegalArgumentException("Choreo mirrors the left modules to the right side");
    }
    if (spec.bumperOffsetYMeters() != 0.0) {
      throw new IllegalArgumentException("Choreo has one 'side' distance for both sides");
    }
  }

  private static void collectDrift(
      String prefix, Map<?, ?> expected, Map<?, ?> actual, List<String> drift) {
    for (Map.Entry<?, ?> entry : expected.entrySet()) {
      String path = prefix + entry.getKey();
      Object wanted = entry.getValue();
      Object found = actual.get(entry.getKey());
      if (wanted instanceof Map<?, ?> wantedMap && wantedMap.containsKey("val")) {
        // The text of an expression is up to the user. "22 in" and "0.5588 m" are both fine.
        if (!(found instanceof Map<?, ?> foundMap)
            || !(foundMap.get("exp") instanceof String)
            || !sameValue(wantedMap.get("val"), foundMap.get("val"))) {
          drift.add(path);
        }
      } else if (wanted instanceof Map<?, ?> wantedMap) {
        collectDrift(path + ".", wantedMap, found instanceof Map<?, ?> map ? map : Map.of(), drift);
      } else if (!sameValue(wanted, found)) {
        drift.add(path);
      }
    }
  }

  private static boolean sameValue(Object wanted, Object found) {
    if (wanted instanceof Number a && found instanceof Number b) {
      double scale = Math.max(1.0, Math.abs(a.doubleValue()));
      return Math.abs(a.doubleValue() - b.doubleValue()) <= RELATIVE_TOLERANCE * scale;
    }
    return wanted.equals(found);
  }

  @SuppressWarnings("unchecked")
  private static Map<String, Object> object(Map<String, Object> parent, String key) {
    return (Map<String, Object>) parent.get(key);
  }

  private static double number(Map<String, Object> parent, String key) {
    return ((Number) parent.get(key)).doubleValue();
  }

  private static double expr(Map<String, Object> parent, String key) {
    return number(object(parent, key), "val");
  }
}
