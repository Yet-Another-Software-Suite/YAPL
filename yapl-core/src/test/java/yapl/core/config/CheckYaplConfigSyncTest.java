// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.SplittableRandom;
import java.util.regex.Pattern;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

/**
 * Checks that one {@link PathingConfig} means the same robot in PathPlanner and in Choreo.
 *
 * <p>Expected values are computed here from the random inputs, never with the code under test. Run
 * only this suite with {@code ./gradlew checkYaplConfigSync}.
 */
@Tag("config-sync")
class CheckYaplConfigSyncTest {
  private static final long SEED = 0x5941504C_2027L;
  private static final int TRIALS = 300;
  private static final double EPS = 1e-9;

  /** The cases of the {@code driveMotorType} switch in PathPlanner's {@code RobotConfig}. */
  private static final Set<String> PATHPLANNER_MOTORS =
      Set.of(
          "krakenX60",
          "krakenX60FOC",
          "falcon500",
          "falcon500FOC",
          "vortex",
          "NEO",
          "CIM",
          "miniCIM");

  /** Random inputs, kept separately so that no getter is needed to know what was put in. */
  private record Robot(
      double length,
      double width,
      double offsetX,
      double moduleX,
      double moduleY,
      double rearModuleX,
      double mass,
      double moi,
      double radius,
      double gearing,
      double cof,
      double motorRadPerSec,
      double motorTorque,
      double currentLimit,
      double maxSpeed,
      double maxAccel,
      double maxAngVelRad,
      double maxAngAccelRad,
      double voltage,
      String motor) {
    static Robot random(SplittableRandom random) {
      List<String> motors = PATHPLANNER_MOTORS.stream().sorted().toList();
      return new Robot(
          random.nextDouble(0.80, 1.10),
          random.nextDouble(0.60, 0.79),
          random.nextDouble(0.01, 0.10) * (random.nextBoolean() ? 1.0 : -1.0),
          random.nextDouble(0.25, 0.35),
          random.nextDouble(0.20, 0.24),
          -random.nextDouble(0.15, 0.19),
          random.nextDouble(35.0, 68.0),
          random.nextDouble(2.0, 9.0),
          random.nextDouble(0.035, 0.055),
          random.nextDouble(4.0, 9.0),
          random.nextDouble(0.8, 2.2),
          random.nextDouble(400.0, 700.0),
          random.nextDouble(1.0, 9.0),
          random.nextDouble(30.0, 120.0),
          random.nextDouble(3.0, 6.0),
          random.nextDouble(3.0, 12.0),
          random.nextDouble(3.0, 14.0),
          random.nextDouble(6.0, 40.0),
          random.nextDouble(11.0, 12.9),
          motors.get(random.nextInt(motors.size())));
    }

    PathingConfig.Builder builder() {
      return PathingConfig.builder()
          .bumperSizeMeters(length, width)
          .bumperOffsetMeters(offsetX, 0.0)
          .moduleLocations(
              moduleX, moduleY, moduleX, -moduleY, rearModuleX, moduleY, rearModuleX, -moduleY)
          .robotMassKg(mass)
          .robotMoiKgM2(moi)
          .driveWheelRadiusMeters(radius)
          .driveGearing(gearing)
          .wheelCof(cof)
          .motorMaxAngularVelocityRadPerSec(motorRadPerSec)
          .motorMaxTorqueNm(motorTorque)
          .driveCurrentLimitAmps(currentLimit)
          .driveMotorType(motor)
          .maxDriveSpeedMps(maxSpeed)
          .maxLinearVelocityMps(0.9 * maxSpeed)
          .maxLinearAccelerationMps2(maxAccel)
          .maxAngularVelocityRadPerSec(maxAngVelRad)
          .maxAngularAccelerationRadPerSec2(maxAngAccelRad)
          .nominalVoltage(voltage);
    }

    PathingConfig config() {
      return builder().build();
    }
  }

  private interface Check {
    void run(Robot robot, String label, SplittableRandom random);
  }

  private static void forAll(Check check) {
    SplittableRandom random = new SplittableRandom(SEED);
    for (int i = 0; i < TRIALS; i++) {
      Robot robot = Robot.random(random);
      check.run(robot, "trial " + i + ": " + robot, random);
    }
  }

  private static String resource(String name) {
    try (InputStream stream = CheckYaplConfigSyncTest.class.getResourceAsStream(name)) {
      return new String(stream.readAllBytes(), StandardCharsets.UTF_8);
    } catch (IOException e) {
      throw new AssertionError(name, e);
    }
  }

  private static final String SETTINGS = resource("pathplanner-settings.json");
  private static final String PROJECT = resource("choreo-project.chor");

  @SuppressWarnings("unchecked")
  private static Map<String, Object> object(Object value) {
    return (Map<String, Object>) assertInstanceOf(Map.class, value);
  }

  private static double number(Object value) {
    return assertInstanceOf(Number.class, value).doubleValue();
  }

  private static double val(Map<String, Object> parent, String key) {
    return number(object(parent.get(key)).get("val"));
  }

  // PathPlanner

  @Test
  void pathPlannerGetsFullSizesAndDegrees() {
    forAll(
        (robot, label, random) -> {
          Map<String, Object> settings =
              SimpleJsonCodec.parseObject(
                  GuiToolConfigContract.mergePathPlannerSettings(SETTINGS, robot.config()));
          Map<String, Double> expected = new LinkedHashMap<>();
          expected.put("robotLength", robot.length());
          expected.put("robotWidth", robot.width());
          expected.put("bumperOffsetX", robot.offsetX());
          expected.put("bumperOffsetY", 0.0);
          expected.put("defaultMaxAngVel", robot.maxAngVelRad() * 180.0 / Math.PI);
          expected.put("defaultMaxAngAccel", robot.maxAngAccelRad() * 180.0 / Math.PI);
          expected.put("defaultMaxVel", 0.9 * robot.maxSpeed());
          expected.put("defaultMaxAccel", robot.maxAccel());
          expected.put("defaultNominalVoltage", robot.voltage());
          expected.put("robotMass", robot.mass());
          expected.put("robotMOI", robot.moi());
          expected.put("driveWheelRadius", robot.radius());
          expected.put("driveGearing", robot.gearing());
          expected.put("maxDriveSpeed", robot.maxSpeed());
          expected.put("driveCurrentLimit", robot.currentLimit());
          expected.put("wheelCOF", robot.cof());
          expected.put("flModuleX", robot.moduleX());
          expected.put("flModuleY", robot.moduleY());
          expected.put("frModuleX", robot.moduleX());
          expected.put("frModuleY", -robot.moduleY());
          expected.put("blModuleX", robot.rearModuleX());
          expected.put("blModuleY", robot.moduleY());
          expected.put("brModuleX", robot.rearModuleX());
          expected.put("brModuleY", -robot.moduleY());
          expected.forEach(
              (key, value) -> assertEquals(value, number(settings.get(key)), EPS, key + label));
          assertEquals(true, settings.get("holonomicMode"), label);
          assertEquals(robot.motor(), settings.get("driveMotorType"), label);
        });
  }

  /** The specification also stores the limits. They must not disagree with the motion profile. */
  @Test
  void theSpecificationStoresTheAngularLimitsInDegrees() {
    forAll(
        (robot, label, random) -> {
          RobotPhysicalSpec spec = robot.config().physicalSpec();
          assertEquals(
              robot.maxAngVelRad() * 180.0 / Math.PI, spec.defaultMaxAngVelDegPerSec(), EPS, label);
          assertEquals(
              robot.maxAngAccelRad() * 180.0 / Math.PI,
              spec.defaultMaxAngAccelDegPerSec2(),
              EPS,
              label);
          Map<String, Object> studio =
              SimpleJsonCodec.parseObject(robot.config().toYaplConfigJson());
          assertEquals(
              robot.maxAngVelRad(), number(studio.get("maxAngularVelocityRadPerSec")), EPS, label);
          assertEquals(robot.length(), number(studio.get("robotLengthMeters")), EPS, label);
          assertEquals(robot.width(), number(studio.get("robotWidthMeters")), EPS, label);
        });
  }

  @Test
  void theMotorNamesAreExactlyTheOnesPathPlannerReads() {
    assertEquals(PATHPLANNER_MOTORS, RobotPhysicalSpec.VALID_DRIVE_MOTORS);
    PathingConfig.Builder builder = Robot.random(new SplittableRandom(SEED)).builder();
    for (String motor : PATHPLANNER_MOTORS) {
      PathingConfig config = builder.driveMotorType(motor).build();
      Map<String, Object> settings =
          SimpleJsonCodec.parseObject(
              GuiToolConfigContract.mergePathPlannerSettings(SETTINGS, config));
      assertEquals(motor, settings.get("driveMotorType"));

      for (String wrong :
          List.of(
              motor.toUpperCase(Locale.ROOT) + "_",
              " " + motor,
              motor + " ",
              Character.toUpperCase(motor.charAt(0)) + motor.substring(1) + "x",
              motor.toLowerCase(Locale.ROOT) + "2")) {
        builder.driveMotorType(wrong);
        assertThrows(IllegalArgumentException.class, builder::build, wrong);
      }
    }
    for (String wrong : List.of("KrakenX60", "krakenx60", "neo", "Neo", "cim", "MiniCIM", "")) {
      builder.driveMotorType(wrong);
      assertThrows(IllegalArgumentException.class, builder::build, wrong);
    }
  }

  // Read, change, write

  @Test
  void mergingKeepsEverythingTheUserOwns() {
    forAll(
        (robot, label, random) -> {
          Map<String, Object> before = SimpleJsonCodec.parseObject(SETTINGS);
          before.put("pathFolders", randomFolders(random));
          before.put("autoFolders", randomFolders(random));
          before.put("robotFeatures", randomFolders(random));
          before.put("futureKey" + random.nextInt(100), randomJson(random, 3));
          String merged =
              GuiToolConfigContract.mergePathPlannerSettings(
                  SimpleJsonCodec.toPrettyJson(before), robot.config());
          Map<String, Object> after = SimpleJsonCodec.parseObject(merged);

          assertEquals(
              List.copyOf(before.keySet()), List.copyOf(after.keySet()), "key order " + label);
          for (String key : before.keySet()) {
            boolean userOwned =
                key.startsWith("futureKey")
                    || Set.of("pathFolders", "autoFolders", "robotFeatures", "robotTrackwidth")
                        .contains(key);
            if (userOwned) {
              assertEquals(before.get(key), after.get(key), key + " " + label);
            }
          }
          assertEquals(
              merged,
              GuiToolConfigContract.mergePathPlannerSettings(merged, robot.config()),
              "a second merge changed the file, " + label);
        });
  }

  @Test
  void mergingAChoreoProjectChangesOnlyTheRobot() {
    forAll(
        (robot, label, random) -> {
          Map<String, Object> before = SimpleJsonCodec.parseObject(PROJECT);
          before.put("futureKey", randomJson(random, 3));
          String merged =
              GuiToolConfigContract.mergeChoreoProject(
                  SimpleJsonCodec.toPrettyJson(before), robot.config().physicalSpec());
          Map<String, Object> after = SimpleJsonCodec.parseObject(merged);
          assertEquals(List.copyOf(before.keySet()), List.copyOf(after.keySet()), label);
          for (String key : before.keySet()) {
            if (!key.equals("config")) {
              assertEquals(before.get(key), after.get(key), key + " " + label);
            }
          }
          Map<String, Object> config = object(after.get("config"));
          assertEquals(object(before.get("config")).keySet(), config.keySet(), label);
          assertEquals(
              object(before.get("config")).get("differentialTrackWidth"),
              config.get("differentialTrackWidth"),
              label);
          assertEquals(
              merged,
              GuiToolConfigContract.mergeChoreoProject(merged, robot.config().physicalSpec()),
              "a second merge changed the file, " + label);
        });
  }

  /** Reads the names from the text, because a parser that mixes them up would hide it. */
  private static List<String> topLevelKeys(String json) {
    return Pattern.compile("^  \"(\\w+)\":", Pattern.MULTILINE)
        .matcher(json)
        .results()
        .map(match -> match.group(1))
        .toList();
  }

  /** Otherwise a change of one number shows up in Git as a change of the whole file. */
  @Test
  void theOrderOfTheFileStaysTheSame() {
    PathingConfig config = Robot.random(new SplittableRandom(SEED)).config();
    assertEquals(30, topLevelKeys(SETTINGS).size());
    assertEquals(
        topLevelKeys(SETTINGS),
        topLevelKeys(GuiToolConfigContract.mergePathPlannerSettings(SETTINGS, config)));
    assertEquals(7, topLevelKeys(PROJECT).size());
    assertEquals(
        topLevelKeys(PROJECT),
        topLevelKeys(GuiToolConfigContract.mergeChoreoProject(PROJECT, config.physicalSpec())));
  }

  /** Choreo reads the version as a whole number and refuses {@code 2.0}. */
  @Test
  void wholeNumbersStayWholeNumbers() {
    RobotPhysicalSpec spec = Robot.random(new SplittableRandom(SEED)).config().physicalSpec();
    String merged = GuiToolConfigContract.mergeChoreoProject(PROJECT, spec);
    assertTrue(merged.contains("\"version\": 2,"), merged);
    assertEquals(
        9007199254740993L, SimpleJsonCodec.parseObject("{\"n\": 9007199254740993}").get("n"));
    assertEquals(2.0, SimpleJsonCodec.parseObject("{\"n\": 2.0}").get("n"));
  }

  private static List<Object> randomFolders(SplittableRandom random) {
    List<Object> folders = new ArrayList<>();
    // Lists of more than 16 values are printed differently.
    int count = random.nextInt(0, 24);
    for (int i = 0; i < count; i++) {
      folders.add(randomText(random));
    }
    return folders;
  }

  private static String randomText(SplittableRandom random) {
    String alphabet = "aZ0 _-/\\\"'{}[]:,\n\t\r\b\f\u0001\u00fc\u4e2d\ud83e\udd16";
    StringBuilder text = new StringBuilder();
    int length = random.nextInt(0, 12);
    for (int i = 0; i < length; i++) {
      text.append(alphabet.charAt(random.nextInt(alphabet.length())));
    }
    return text.toString();
  }

  private static Object randomJson(SplittableRandom random, int depth) {
    return switch (random.nextInt(depth > 0 ? 7 : 5)) {
      case 0 -> null;
      case 1 -> random.nextBoolean();
      case 2 -> random.nextLong(-1_000_000_000_000L, 1_000_000_000_000L);
      case 3 -> random.nextDouble(-1.0, 1.0) * Math.pow(10.0, random.nextInt(-12, 13));
      case 4 -> randomText(random);
      case 5 -> {
        List<Object> list = new ArrayList<>();
        for (int i = random.nextInt(0, 5); i > 0; i--) {
          list.add(randomJson(random, depth - 1));
        }
        yield list;
      }
      default -> {
        Map<String, Object> map = new LinkedHashMap<>();
        for (int i = random.nextInt(0, 5); i > 0; i--) {
          map.put(randomText(random), randomJson(random, depth - 1));
        }
        yield map;
      }
    };
  }

  // Choreo

  @Test
  void choreoGetsHalfSizesAndTheSpeedOfTheMotorShaft() {
    forAll(
        (robot, label, random) -> {
          Map<String, Object> config =
              object(
                  SimpleJsonCodec.parseObject(
                          GuiToolConfigContract.mergeChoreoProject(
                              PROJECT, robot.config().physicalSpec()))
                      .get("config"));
          Map<String, Object> bumper = object(config.get("bumper"));
          assertEquals(robot.length() / 2 + robot.offsetX(), val(bumper, "front"), EPS, label);
          assertEquals(robot.length() / 2 - robot.offsetX(), val(bumper, "back"), EPS, label);
          assertEquals(robot.width() / 2, val(bumper, "side"), EPS, label);

          assertEquals(robot.motorRadPerSec(), val(config, "vmax"), EPS, label);
          assertEquals(robot.motorTorque(), val(config, "tmax"), EPS, label);
          assertEquals(robot.gearing(), val(config, "gearing"), EPS, label);
          assertEquals(robot.radius(), val(config, "radius"), EPS, label);
          assertEquals(robot.mass(), val(config, "mass"), EPS, label);
          assertEquals(robot.moi(), val(config, "inertia"), EPS, label);
          assertEquals(robot.cof(), val(config, "cof"), EPS, label);

          Map<String, Object> frontLeft = object(config.get("frontLeft"));
          Map<String, Object> backLeft = object(config.get("backLeft"));
          assertEquals(robot.moduleX(), val(frontLeft, "x"), EPS, label);
          assertEquals(robot.moduleY(), val(frontLeft, "y"), EPS, label);
          assertEquals(robot.rearModuleX(), val(backLeft, "x"), EPS, label);
          assertEquals(robot.moduleY(), val(backLeft, "y"), EPS, label);
        });
  }

  /** Choreo refuses the whole project if one number is not a pair of {@code exp} and {@code val}. */
  @Test
  void everyChoreoNumberIsAnExpressionThatEvaluatesToItsValue() {
    Map<String, String> units =
        Map.of(
            "mass", "kg",
            "inertia", "kg m ^ 2",
            "gearing", "",
            "cof", "",
            "vmax", "rad / s",
            "tmax", "N * m");
    forAll(
        (robot, label, random) -> {
          Map<String, Object> config =
              object(
                  SimpleJsonCodec.parseObject(
                          GuiToolConfigContract.mergeChoreoProject(
                              PROJECT, robot.config().physicalSpec()))
                      .get("config"));
          config.remove("differentialTrackWidth");
          int count = 0;
          for (Map.Entry<String, Object> entry : config.entrySet()) {
            Map<String, Object> value = object(entry.getValue());
            if (value.containsKey("exp")) {
              assertExpression(value, units.getOrDefault(entry.getKey(), "m"), label);
              count++;
            } else {
              for (Object nested : value.values()) {
                assertExpression(object(nested), "m", entry.getKey() + " " + label);
                count++;
              }
            }
          }
          assertEquals(14, count, label);
        });
  }

  private static void assertExpression(Map<String, Object> value, String unit, String label) {
    assertEquals(Set.of("exp", "val"), value.keySet(), label);
    String text = assertInstanceOf(String.class, value.get("exp"), label);
    String[] parts = text.split(" ", 2);
    assertEquals(unit, parts.length > 1 ? parts[1] : "", text + " " + label);
    assertFalse(parts[0].contains("E"), text + " " + label);
    assertEquals(number(value.get("val")), Double.parseDouble(parts[0]), 0.0, text + " " + label);
  }

  @Test
  void theDefaultMotorSpeedIsSixThousandRpmAtTheShaft() {
    PathingConfig config =
        PathingConfig.builder()
            .robotMassKg(55.0)
            .robotMoiKgM2(5.0)
            .driveWheelRadiusMeters(0.0508)
            .driveGearing(6.12)
            .maxDriveSpeedMps(4.5)
            .wheelCof(1.2)
            .symmetricModuleLocations(0.28, 0.28)
            .bumperSizeMeters(0.9, 0.9)
            .maxLinearVelocityMps(4.0)
            .maxLinearAccelerationMps2(6.0)
            .maxAngularVelocityRadPerSec(9.0)
            .maxAngularAccelerationRadPerSec2(18.0)
            .build();
    Map<String, Object> robot =
        object(
            SimpleJsonCodec.parseObject(
                    GuiToolConfigContract.mergeChoreoProject(PROJECT, config.physicalSpec()))
                .get("config"));
    assertEquals(6000.0, val(robot, "vmax") * 60.0 / (2.0 * Math.PI), 0.01);
  }

  @Test
  void choreoRejectsRobotsWhoseSidesDiffer() {
    forAll(
        (robot, label, random) -> {
          int coordinate = random.nextInt(8);
          double error = random.nextDouble(2e-6, 0.05) * (random.nextBoolean() ? 1.0 : -1.0);
          RobotPhysicalSpec crooked = withModuleError(robot, coordinate, error);
          String detail = "coordinate " + coordinate + " off by " + error + ", " + label;
          assertFalse(crooked.isLeftRightSymmetric(), detail);
          assertThrows(
              IllegalArgumentException.class,
              () -> GuiToolConfigContract.mergeChoreoProject(PROJECT, crooked),
              detail);
          assertThrows(
              IllegalArgumentException.class,
              () -> GuiToolConfigContract.choreoDrift(PROJECT, crooked),
              detail);

          RobotPhysicalSpec rounded = withModuleError(robot, coordinate, 0.5e-6);
          assertTrue(rounded.isLeftRightSymmetric(), detail);
          assertDoesNotThrow(
              () -> GuiToolConfigContract.mergeChoreoProject(PROJECT, rounded), detail);

          RobotPhysicalSpec shifted =
              robot.builder().bumperOffsetMeters(0.0, error).build().physicalSpec();
          assertThrows(
              IllegalArgumentException.class,
              () -> GuiToolConfigContract.mergeChoreoProject(PROJECT, shifted),
              label);
        });
  }

  private static RobotPhysicalSpec withModuleError(Robot robot, int coordinate, double error) {
    double[] at = {
      robot.moduleX(), robot.moduleY(), robot.moduleX(), -robot.moduleY(),
      robot.rearModuleX(), robot.moduleY(), robot.rearModuleX(), -robot.moduleY()
    };
    at[coordinate] += error;
    return robot
        .builder()
        .moduleLocations(at[0], at[1], at[2], at[3], at[4], at[5], at[6], at[7])
        .build()
        .physicalSpec();
  }

  @Test
  void aChoreoProjectCannotBeMadeFromNothing() {
    RobotPhysicalSpec spec = Robot.random(new SplittableRandom(SEED)).config().physicalSpec();
    for (String empty : new String[] {null, "", "{}", "{\"config\": 3}"}) {
      assertThrows(
          IllegalArgumentException.class,
          () -> GuiToolConfigContract.mergeChoreoProject(empty, spec),
          () -> "project: " + empty);
    }
  }

  // Both tools

  @Test
  void bothFilesTogetherGiveTheSameRobotBack() {
    forAll(
        (robot, label, random) -> {
          PathingConfig config = robot.config();
          String settings = GuiToolConfigContract.mergePathPlannerSettings(SETTINGS, config);
          String project = GuiToolConfigContract.mergeChoreoProject(PROJECT, config.physicalSpec());
          PathingConfig back = GuiToolConfigContract.readBoth(settings, project);

          assertEquals(
              robot.maxAngVelRad(), back.motionProfile().maxAngularVelocityRadPerSec(), EPS);
          assertEquals(
              robot.maxAngAccelRad(),
              back.motionProfile().maxAngularAccelerationRadPerSec2(),
              EPS,
              label);
          assertEquals(robot.length(), back.physicalSpec().robotLengthMeters(), EPS, label);
          assertEquals(robot.width(), back.physicalSpec().robotWidthMeters(), EPS, label);
          assertEquals(robot.offsetX(), back.physicalSpec().bumperOffsetXMeters(), EPS, label);
          assertEquals(robot.motor(), back.physicalSpec().driveMotorType(), label);
          assertEquals(List.of(), GuiToolConfigContract.pathPlannerDrift(settings, back), label);
          assertEquals(
              List.of(), GuiToolConfigContract.choreoDrift(project, back.physicalSpec()), label);

          // The mass, wheel and gearing are stored in both files.
          Map<String, Object> pathPlanner = SimpleJsonCodec.parseObject(settings);
          Map<String, Object> choreo = object(SimpleJsonCodec.parseObject(project).get("config"));
          Map<String, Object> bumper = object(choreo.get("bumper"));
          assertEquals(
              number(pathPlanner.get("robotLength")),
              val(bumper, "front") + val(bumper, "back"),
              EPS,
              label);
          assertEquals(
              number(pathPlanner.get("robotWidth")), 2.0 * val(bumper, "side"), EPS, label);
          assertEquals(number(pathPlanner.get("robotMass")), val(choreo, "mass"), EPS, label);
          assertEquals(
              number(pathPlanner.get("driveWheelRadius")), val(choreo, "radius"), EPS, label);
          assertEquals(number(pathPlanner.get("driveGearing")), val(choreo, "gearing"), EPS, label);
        });
  }

  @Test
  void everyChangedNumberIsReportedByName() {
    forAll(
        (robot, label, random) -> {
          PathingConfig config = robot.config();
          String settings = GuiToolConfigContract.mergePathPlannerSettings(SETTINGS, config);
          String project = GuiToolConfigContract.mergeChoreoProject(PROJECT, config.physicalSpec());
          assertEquals(List.of(), GuiToolConfigContract.pathPlannerDrift(settings, config), label);
          assertEquals(
              List.of(), GuiToolConfigContract.choreoDrift(project, config.physicalSpec()), label);

          Map<String, Object> changed = SimpleJsonCodec.parseObject(settings);
          List<String> keys =
              List.of("robotWidth", "robotLength", "defaultMaxAngVel", "frModuleY", "robotMass");
          String key = keys.get(random.nextInt(keys.size()));
          changed.put(key, number(changed.get(key)) * 1.001);
          assertEquals(
              List.of(key),
              GuiToolConfigContract.pathPlannerDrift(SimpleJsonCodec.toPrettyJson(changed), config),
              label);

          Map<String, Object> root = SimpleJsonCodec.parseObject(project);
          Map<String, Object> choreo = object(root.get("config"));
          object(object(choreo.get("bumper")).get("side")).put("val", robot.width());
          // Old files may hold a plain number here.
          choreo.put("cof", robot.cof());
          assertEquals(
              List.of("config.bumper.side", "config.cof"),
              GuiToolConfigContract.choreoDrift(
                      SimpleJsonCodec.toPrettyJson(root), config.physicalSpec())
                  .stream()
                  .sorted()
                  .toList(),
              label);
        });
  }
}
