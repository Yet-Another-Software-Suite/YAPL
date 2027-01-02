// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.verify;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.RobotController;
import yapl.commands3.PathingCommands;
import yapl.core.AllianceFlipper;
import yapl.core.AllianceFlipper.FlipMode;
import yapl.core.FieldCoordinateSystem;
import yapl.core.MotionConstraints;
import yapl.core.MotionController;
import yapl.core.MotionController.MotionState;
import yapl.core.config.PathingConfig;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.safety.CbfObstacleFilter;
import yapl.core.trajectory.AutoPath;
import yapl.core.trajectory.YaplPathConstraintValidator.ValidationReport;
import yapl.verify.YaplHeadlessCommandHarness.Sample;

/** Nothing here initializes the HAL or enables the Driver Station: the harness needs neither. */
final class YaplHeadlessCommandVerifyTest {
  private static final double FIELD_LENGTH = 16.0;
  private static final double FIELD_WIDTH = 8.0;
  private static final double LAG_SECONDS = 0.05;
  private static final Pose2d START = new Pose2d(-5.0, 0.0, new Rotation2d());
  private static final Pose2d GOAL = new Pose2d(5.0, 0.0, Rotation2d.fromDegrees(90.0));
  private static final MotionConstraints LIMITS =
      new MotionConstraints(
          3.0, 4.0, Math.toRadians(360.0), Math.toRadians(720.0), 0.04, 0.04, 1.0, 2.0);

  /** A robot on an empty field, with everything needed to make path commands for it. */
  private static final class Rig {
    final NavGrid grid = new NavGrid(FIELD_LENGTH, FIELD_WIDTH, 0.25);
    final MotionController controller =
        new MotionController(
            new BitSetThetaStarPathfinder(grid),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            new AllianceFlipper(FIELD_LENGTH, FIELD_WIDTH, FlipMode.ROTATIONAL_180),
            () -> false);
    final YaplHeadlessCommandHarness harness =
        new YaplHeadlessCommandHarness(controller, START, 0.02, LAG_SECONDS);

    Command pathfindTo(Pose2d goal) {
      return PathingCommands.pathfindToPose(
          controller, harness.drive(), harness.mechanism(), goal, LIMITS);
    }

    double speed() {
      ChassisVelocities v = harness.velocity();
      return Math.hypot(v.vx, v.vy);
    }
  }

  private static void assertAtRestOn(Pose2d goal, Rig rig) {
    assertEquals(MotionState.ARRIVED, rig.controller.getState());
    Pose2d end = rig.harness.pose();
    double error = end.getTranslation().getDistance(goal.getTranslation());
    assertTrue(error <= LIMITS.positionToleranceMeters(), "position error " + error);
    assertEquals(
        0.0,
        end.getRotation().minus(goal.getRotation()).getRadians(),
        LIMITS.headingToleranceRad());
    ChassisVelocities last = rig.harness.commandedVelocity();
    assertEquals(0.0, Math.hypot(last.vx, last.vy), 0.0);
    assertEquals(0.0, last.omega, 0.0);
  }

  private static void assertWithinSpeedLimit(List<Sample> trace) {
    for (Sample s : trace) {
      assertTrue(
          s.commandedSpeedMps() <= LIMITS.maxLinearMps() + 1e-9,
          () -> "over the speed limit: " + s);
    }
  }

  @Test
  void commandStartsFromRestOnItsOwnSchedulerAndLimitsAcceleration() {
    Rig rig = new Rig();
    Command command = rig.pathfindTo(GOAL);
    assertNotSame(Scheduler.getDefault(), rig.harness.scheduler());

    rig.harness.schedule(command);
    assertEquals(MotionState.IDLE, rig.controller.getState());
    Sample first = rig.harness.step();

    assertEquals(0.0, first.timeSeconds(), 0.0);
    assertEquals(MotionState.FOLLOWING_POLYLINE, first.state());
    assertTrue(first.commanded().vx > 0.0);
    assertTrue(rig.harness.scheduler().isRunning(command));
    assertFalse(Scheduler.getDefault().isScheduledOrRunning(command));

    rig.harness.step(20);
    List<Sample> trace = rig.harness.trace();
    for (int i = 1; i < trace.size(); i++) {
      double dv = trace.get(i).commandedSpeedMps() - trace.get(i - 1).commandedSpeedMps();
      assertTrue(dv <= LIMITS.maxLinearAccelMps2() * 0.02 + 1e-9, "step " + i + " jumped " + dv);
    }
  }

  @Test
  void commandCruisesThenBrakesToRestOnTheGoal() {
    Rig rig = new Rig();
    Command command = rig.pathfindTo(GOAL);
    rig.harness.schedule(command);

    assertTrue(rig.harness.runUntilDone(command, 15.0));
    assertAtRestOn(GOAL, rig);

    List<Sample> trace = rig.harness.trace();
    assertWithinSpeedLimit(trace);
    List<Sample> middle = trace.stream().filter(s -> Math.abs(s.pose().getX()) <= 1.5).toList();
    assertFalse(middle.isEmpty());
    for (Sample s : middle) {
      assertEquals(LIMITS.maxLinearMps(), s.speedMps(), 0.05);
      assertEquals(0.0, s.pose().getY(), 0.15);
      assertEquals(MotionState.FOLLOWING_POLYLINE, s.state());
    }
    assertTrue(trace.stream().anyMatch(s -> s.state() == MotionState.CLOSE_IN_ALIGN));
    for (Sample s : trace) {
      assertTrue(
          s.pose().getX() <= GOAL.getX() + LIMITS.positionToleranceMeters(),
          () -> "drove past the goal: " + s);
    }
  }

  @Test
  void replanMidRunReplacesTheOldCommandAndAvoidsTheNewObstacle() {
    Rig rig = new Rig();
    Command original = rig.pathfindTo(GOAL);
    rig.harness.schedule(original);
    while (rig.harness.pose().getX() < -2.0) {
      rig.harness.step();
    }
    double speedBefore = rig.speed();
    assertTrue(speedBefore > 2.0);

    Translation2d obstacle = new Translation2d(1.5, 0.0);
    rig.grid.addDynamicCircle(obstacle, 1.0);
    Pose2d newGoal = new Pose2d(5.0, 1.0, new Rotation2d());
    Command replanned = rig.pathfindTo(newGoal);
    rig.harness.schedule(replanned);
    Sample handoff = rig.harness.step();

    assertFalse(rig.harness.scheduler().isScheduledOrRunning(original));
    assertTrue(rig.harness.scheduler().isRunning(replanned));
    assertEquals(MotionState.FOLLOWING_POLYLINE, handoff.state());
    assertEquals(newGoal, rig.controller.getActiveGoal());
    assertTrue(
        handoff.commandedSpeedMps() > speedBefore - 0.2, "stopped while replanning: " + handoff);

    assertTrue(rig.harness.runUntilDone(replanned, 15.0));
    assertAtRestOn(newGoal, rig);
    assertWithinSpeedLimit(rig.harness.trace());
    double clearance =
        rig.harness.trace().stream()
            .mapToDouble(s -> s.pose().getTranslation().getDistance(obstacle))
            .min()
            .orElseThrow();
    assertTrue(clearance > 0.75, "clearance " + clearance);
  }

  @Test
  void cancelMidRunStopsTheRobot() {
    Rig rig = new Rig();
    Command command = rig.pathfindTo(GOAL);
    rig.harness.schedule(command);
    rig.harness.step(75);
    assertTrue(rig.speed() > 2.0);

    rig.harness.cancel(command);
    Sample after = rig.harness.step();

    assertFalse(rig.harness.scheduler().isScheduledOrRunning(command));
    assertEquals(MotionState.IDLE, after.state());
    assertEquals(0.0, after.commandedSpeedMps(), 0.0);
    rig.harness.step(50);
    assertEquals(0.0, rig.speed(), 1e-6);
  }

  @Test
  void followTrajectoryCommandEndsOnTheFinalPose() {
    Rig rig = new Rig();
    Pose2d end = new Pose2d(2.0, 2.0, Rotation2d.fromDegrees(45.0));
    AutoPath path =
        new AutoPath(
            "verify",
            List.of(START, new Pose2d(-1.0, 0.0, new Rotation2d()), end),
            List.of(),
            List.of(),
            2.5,
            null);
    Command command =
        PathingCommands.followTrajectory(
            rig.controller, rig.harness.drive(), rig.harness.mechanism(), path, LIMITS);
    rig.harness.schedule(command);

    assertEquals(MotionState.FOLLOWING_TRAJECTORY, rig.harness.step().state());
    assertTrue(rig.harness.runUntilDone(command, 15.0));
    assertAtRestOn(end, rig);
    assertWithinSpeedLimit(rig.harness.trace());
  }

  @Test
  void runUntilDoneReportsATimeout() {
    Rig rig = new Rig();
    Command command = rig.pathfindTo(GOAL);
    rig.harness.schedule(command);
    assertFalse(rig.harness.runUntilDone(command, 0.5));
    assertEquals(0.5, rig.harness.timeSeconds(), 0.02 + 1e-9);
    assertTrue(rig.harness.scheduler().isRunning(command));
  }

  @Test
  void interleavedRunsGiveExactlyTheSameTraceAsOneRunAlone() {
    Rig alone = new Rig();
    Command aloneCommand = alone.pathfindTo(GOAL);
    alone.harness.schedule(aloneCommand);
    alone.harness.step(300);

    Rig first = new Rig();
    Rig second = new Rig();
    first.harness.schedule(first.pathfindTo(GOAL));
    first.harness.step(40);
    second.harness.schedule(second.pathfindTo(GOAL));
    for (int i = 0; i < 300; i++) {
      if (i < 260) {
        first.harness.step();
      }
      second.harness.step();
    }

    assertSameTrace(alone.harness.trace(), first.harness.trace());
    assertSameTrace(alone.harness.trace(), second.harness.trace());
  }

  private static void assertSameTrace(List<Sample> expected, List<Sample> actual) {
    assertEquals(expected.size(), actual.size());
    for (int i = 0; i < expected.size(); i++) {
      Sample e = expected.get(i);
      Sample a = actual.get(i);
      assertEquals(e.timeSeconds(), a.timeSeconds(), 0.0);
      assertEquals(e.state(), a.state());
      assertEquals(e.pose().getX(), a.pose().getX(), 0.0);
      assertEquals(e.pose().getY(), a.pose().getY(), 0.0);
      assertEquals(e.pose().getRotation().getRadians(), a.pose().getRotation().getRadians(), 0.0);
      assertEquals(e.commanded().vx, a.commanded().vx, 0.0);
      assertEquals(e.commanded().vy, a.commanded().vy, 0.0);
      assertEquals(e.commanded().omega, a.commanded().omega, 0.0);
    }
  }

  @Test
  void virtualClockIsVisibleOnlyInsideTheHarness() {
    Rig rig = new Rig();
    long[] inside = new long[1];
    long[] otherThread = new long[1];
    rig.harness
        .scheduler()
        .addPeriodic(
            () -> {
              inside[0] = RobotController.getTime();
              Thread thread = new Thread(() -> otherThread[0] = RobotController.getTime());
              thread.start();
              try {
                thread.join();
              } catch (InterruptedException e) {
                throw new IllegalStateException(e);
              }
            });
    rig.harness.step(4);
    assertEquals(60_000_000L, inside[0]);

    long before = RobotController.getMonotonicTime();
    long now = RobotController.getTime();
    assertTrue(now >= before, "virtual clock was left installed");
    assertTrue(otherThread[0] > 0L && otherThread[0] <= before && otherThread[0] != inside[0]);
  }

  @Test
  void nonFiniteCommandFailsTheRunAndRestoresTheClock() {
    Rig rig = new Rig();
    Command broken =
        rig.harness
            .mechanism()
            .run(
                coroutine ->
                    rig.harness
                        .drive()
                        .fieldSpeedsConsumer()
                        .accept(new ChassisVelocities(Double.NaN, 0.0, 0.0)))
            .named("Broken");
    rig.harness.schedule(broken);
    IllegalStateException e = assertThrows(IllegalStateException.class, rig.harness::step);
    assertTrue(e.getMessage().contains("Non-finite"), e.getMessage());
    long before = RobotController.getMonotonicTime();
    assertTrue(RobotController.getTime() >= before);
  }

  @ParameterizedTest
  @ValueSource(doubles = {0.0, -0.02, 5e-4, 0.11, Double.NaN})
  void harnessRefusesPeriodsTheCommandsWouldClamp(double period) {
    MotionController controller = new Rig().controller;
    assertThrows(
        IllegalArgumentException.class,
        () -> new YaplHeadlessCommandHarness(controller, START, period, 0.0));
  }

  private static PathingConfig.Builder validConfig() {
    return PathingConfig.builder()
        .robotMassKg(56.0)
        .robotMoiKgM2(6.2)
        .driveWheelRadiusMeters(0.0508)
        .driveGearing(6.12)
        .maxDriveSpeedMps(4.8)
        .wheelCof(1.2)
        .symmetricModuleLocations(0.28, 0.25)
        .bumperSizeMeters(0.86, 0.80)
        .maxLinearVelocityMps(4.5)
        .maxLinearAccelerationMps2(6.0)
        .maxAngularVelocityDegPerSec(540.0)
        .maxAngularAccelerationDegPerSec2(720.0)
        .translationPid(4.5, 0.0, 0.1)
        .rotationPid(5.0, 0.0, 0.15);
  }

  private static NavGrid grid(FieldCoordinateSystem system) {
    return new NavGrid(FIELD_LENGTH, FIELD_WIDTH, 0.25, system);
  }

  private static AllianceFlipper flipper(FieldCoordinateSystem system) {
    return new AllianceFlipper(FIELD_LENGTH, FIELD_WIDTH, FlipMode.ROTATIONAL_180, system);
  }

  private static void assertViolations(ValidationReport report, String... parts) {
    assertEquals(parts.length, report.violations().size(), () -> report.violations().toString());
    for (int i = 0; i < parts.length; i++) {
      String violation = report.violations().get(i);
      assertTrue(violation.contains(parts[i]), violation);
    }
  }

  @ParameterizedTest
  @EnumSource(FieldCoordinateSystem.class)
  void consistentConfigIsValidInEitherCoordinateSystem(FieldCoordinateSystem system) {
    assertViolations(
        YaplConfigInvariantsValidator.validate(
            validConfig().build(), LIMITS, system, grid(system), flipper(system)));
  }

  @Test
  void validateCollectsProblemsFromEveryPart() {
    PathingConfig swappedFrontAndBack = validConfig().symmetricModuleLocations(-0.28, 0.25).build();
    assertViolations(
        YaplConfigInvariantsValidator.validate(
            swappedFrontAndBack,
            LIMITS,
            FieldCoordinateSystem.CENTER_RED,
            grid(FieldCoordinateSystem.BLUE_WALL),
            flipper(FieldCoordinateSystem.CENTER_RED)),
        "left wheelbase",
        "right wheelbase",
        "NavGrid uses BLUE_WALL");
  }

  @ParameterizedTest
  @ValueSource(doubles = {0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY})
  void everyBadLimitAndDistanceIsReported(double bad) {
    assertViolations(
        YaplConfigInvariantsValidator.validateLimits(bad, bad, bad, bad),
        "maxLinearMps",
        "maxLinearAccelMps2",
        "maxAngularRadPerSec",
        "maxAngularAccelRadPerSec2");
    assertViolations(YaplConfigInvariantsValidator.validateLimits(3.0, 4.0, bad, 9.0), "Angular");
    assertViolations(
        YaplConfigInvariantsValidator.validateGeometry(bad, bad), "wheelbase", "trackwidth");
  }

  @Test
  void positiveLimitsAndDistancesAreValid() {
    assertTrue(YaplConfigInvariantsValidator.validateLimits(3.0, 4.0, 6.0, 9.0).valid());
    assertTrue(YaplConfigInvariantsValidator.validateGeometry(0.56, 0.5).valid());
  }

  @Test
  void swappedSidesAndInchPositionsAreReported() {
    assertViolations(
        YaplConfigInvariantsValidator.validateGeometry(
            validConfig().symmetricModuleLocations(0.28, -0.25).build().physicalSpec()),
        "front trackwidth",
        "back trackwidth");
    assertViolations(
        YaplConfigInvariantsValidator.validateGeometry(
            validConfig().symmetricModuleLocations(11.0, 0.25).build().physicalSpec()),
        "larger than the bumpers",
        "larger than the bumpers");
  }

  @Test
  void badGainsAreReportedByName() {
    Map<String, Double> gains = new LinkedHashMap<>();
    gains.put("good", 3.5);
    gains.put("zero", 0.0);
    gains.put("nan", Double.NaN);
    gains.put("infinite", Double.POSITIVE_INFINITY);
    gains.put("negative", -1.0);
    gains.put("missing", null);
    assertViolations(
        YaplConfigInvariantsValidator.validateGains(gains),
        "gain nan",
        "gain infinite",
        "gain negative",
        "gain missing");
  }

  @Test
  void mixedCoordinateSystemsAndFieldSizesAreReported() {
    FieldCoordinateSystem center = FieldCoordinateSystem.CENTER_RED;
    FieldCoordinateSystem blueWall = FieldCoordinateSystem.BLUE_WALL;
    assertViolations(
        YaplConfigInvariantsValidator.validateFieldAlignment(
            center, grid(center), flipper(blueWall)),
        "AllianceFlipper uses BLUE_WALL");
    assertViolations(
        YaplConfigInvariantsValidator.validateFieldAlignment(
            center, grid(blueWall), flipper(blueWall)),
        "NavGrid uses BLUE_WALL",
        "AllianceFlipper uses BLUE_WALL");
    assertViolations(
        YaplConfigInvariantsValidator.validateFieldAlignment(
            center, grid(center), new AllianceFlipper(16.5, 8.2, FlipMode.ROTATIONAL_180)),
        "field length",
        "field width");
  }
}
