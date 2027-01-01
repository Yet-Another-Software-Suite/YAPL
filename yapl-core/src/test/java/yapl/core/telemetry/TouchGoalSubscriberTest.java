// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.telemetry;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import yapl.core.AllianceFlipper;
import yapl.core.AllianceFlipper.FlipMode;
import yapl.core.DriveInterface;
import yapl.core.FieldCoordinateSystem;
import yapl.core.MotionConstraints;
import yapl.core.MotionController;
import yapl.core.MotionController.MotionState;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.safety.CbfObstacleFilter;
import yapl.core.telemetry.TouchGoalSubscriber.PollStatus;

final class TouchGoalSubscriberTest {
  private NetworkTableInstance nt;
  private NetworkTable touchTable;

  @BeforeEach
  void setUp() {
    nt = NetworkTableInstance.create();
    touchTable = nt.getTable(TouchGoalSubscriber.DEFAULT_TABLE_PATH);
  }

  @AfterEach
  void tearDown() {
    nt.close();
  }

  private void publishGoal(double x, double y, double headingDeg, long seqNum) {
    touchTable.getEntry(TouchGoalSubscriber.KEY_X).setDouble(x);
    touchTable.getEntry(TouchGoalSubscriber.KEY_Y).setDouble(y);
    touchTable.getEntry(TouchGoalSubscriber.KEY_HEADING_DEG).setDouble(headingDeg);
    touchTable.getEntry(TouchGoalSubscriber.KEY_SEQ_NUM).setInteger(seqNum);
  }

  @Test
  void monotonicSeqNumDeduplicatesRepeatedAndDecreasingCounters() {
    List<Pose2d> received = new ArrayList<>();
    AtomicInteger cancels = new AtomicInteger();

    try (TouchGoalSubscriber sub =
        new TouchGoalSubscriber(
            touchTable,
            16.541,
            8.069,
            FieldCoordinateSystem.CENTER_RED,
            0.0,
            received::add,
            cancels::incrementAndGet)) {

      // Default seqNum=0 never triggers
      assertEquals(PollStatus.NO_CHANGE, sub.poll());
      assertTrue(received.isEmpty());

      // Negative seqNum never triggers
      publishGoal(1.0, 0.5, 45.0, -3L);
      assertEquals(PollStatus.NO_CHANGE, sub.poll());
      assertTrue(received.isEmpty());

      // First strictly positive seqNum=1 triggers once
      publishGoal(2.25, -1.5, 90.0, 1L);
      assertEquals(PollStatus.GOAL_ACCEPTED, sub.poll());
      assertEquals(1, received.size());
      assertEquals(2.25, received.get(0).getX(), 1e-9);
      assertEquals(-1.5, received.get(0).getY(), 1e-9);
      assertEquals(90.0, received.get(0).getRotation().getDegrees(), 1e-9);
      assertEquals(1L, sub.getLastSeqNum());
      assertEquals(1L, touchTable.getEntry(TouchGoalSubscriber.KEY_ACK_SEQ).getInteger(-1L));
      assertEquals(
          PollStatus.GOAL_ACCEPTED.name(),
          touchTable.getEntry(TouchGoalSubscriber.KEY_STATUS).getString(""));

      // Polling again with identical seqNum=1 is deduplicated
      assertEquals(PollStatus.NO_CHANGE, sub.poll());
      assertEquals(1, received.size());

      // Changing x/y/headingDeg without bumping seqNum does NOT trigger
      touchTable.getEntry(TouchGoalSubscriber.KEY_X).setDouble(3.0);
      touchTable.getEntry(TouchGoalSubscriber.KEY_Y).setDouble(1.0);
      touchTable.getEntry(TouchGoalSubscriber.KEY_HEADING_DEG).setDouble(-45.0);
      assertEquals(PollStatus.NO_CHANGE, sub.poll());
      assertEquals(1, received.size());

      // Bumping seqNum from 1 -> 5 triggers
      publishGoal(-3.0, 2.0, -135.0, 5L);
      assertEquals(PollStatus.GOAL_ACCEPTED, sub.poll());
      assertEquals(2, received.size());
      assertEquals(-3.0, received.get(1).getX(), 1e-9);
      assertEquals(2.0, received.get(1).getY(), 1e-9);
      assertEquals(-135.0, received.get(1).getRotation().getDegrees(), 1e-9);
      assertEquals(5L, sub.getLastSeqNum());

      // Decreasing seqNum (e.g. dashboard reload resetting counter to 1 or 4) is ignored
      publishGoal(0.0, 0.0, 0.0, 1L);
      assertEquals(PollStatus.NO_CHANGE, sub.poll());
      publishGoal(0.0, 0.0, 0.0, 4L);
      assertEquals(PollStatus.NO_CHANGE, sub.poll());
      publishGoal(0.0, 0.0, 0.0, 5L);
      assertEquals(PollStatus.NO_CHANGE, sub.poll());
      assertEquals(2, received.size());

      // Next strictly greater seqNum=6 triggers again
      publishGoal(0.0, 0.0, 180.0, 6L);
      assertEquals(PollStatus.GOAL_ACCEPTED, sub.poll());
      assertEquals(3, received.size());
      assertEquals(0, cancels.get());
    }
  }

  @Test
  void rejectsOutOfBoundsAndNonFiniteTargetsAndConsumesSequenceNumber() {
    List<Pose2d> received = new ArrayList<>();
    try (TouchGoalSubscriber sub =
        new TouchGoalSubscriber(
            touchTable,
            16.541,
            8.069,
            FieldCoordinateSystem.CENTER_RED,
            0.25,
            received::add,
            () -> {})) {

      // Beyond +X wall (max is 8.2705 - 0.25 = 8.0205)
      publishGoal(8.10, 0.0, 0.0, 1L);
      assertEquals(PollStatus.REJECTED_OUT_OF_BOUNDS, sub.poll());
      assertTrue(received.isEmpty());
      assertEquals(
          PollStatus.REJECTED_OUT_OF_BOUNDS.name(),
          touchTable.getEntry(TouchGoalSubscriber.KEY_STATUS).getString(""));

      // Fixing x without incrementing seqNum still does NOT trigger because seqNum=1 was consumed
      touchTable.getEntry(TouchGoalSubscriber.KEY_X).setDouble(1.0);
      assertEquals(PollStatus.NO_CHANGE, sub.poll());
      assertTrue(received.isEmpty());

      // Beyond -X, +Y, -Y walls
      publishGoal(-8.50, 0.0, 0.0, 2L);
      assertEquals(PollStatus.REJECTED_OUT_OF_BOUNDS, sub.poll());
      publishGoal(0.0, 4.00, 0.0, 3L);
      assertEquals(PollStatus.REJECTED_OUT_OF_BOUNDS, sub.poll());
      publishGoal(0.0, -3.90, 0.0, 4L);
      assertEquals(PollStatus.REJECTED_OUT_OF_BOUNDS, sub.poll());
      assertTrue(received.isEmpty());

      // Non-finite x, y, headingDeg
      publishGoal(Double.NaN, 0.0, 0.0, 5L);
      assertEquals(PollStatus.REJECTED_NON_FINITE, sub.poll());
      publishGoal(0.0, Double.POSITIVE_INFINITY, 0.0, 6L);
      assertEquals(PollStatus.REJECTED_NON_FINITE, sub.poll());
      publishGoal(0.0, 0.0, Double.NEGATIVE_INFINITY, 7L);
      assertEquals(PollStatus.REJECTED_NON_FINITE, sub.poll());
      assertTrue(received.isEmpty());

      // Valid interior target succeeds
      publishGoal(7.90, -3.70, 30.0, 8L);
      assertEquals(PollStatus.GOAL_ACCEPTED, sub.poll());
      assertEquals(1, received.size());
      assertTrue(sub.getLastAcceptedGoal().isPresent());
    }
  }

  @Test
  void rejectsMissingCoordinatesBeforeFirstPublish() {
    List<Pose2d> received = new ArrayList<>();
    try (TouchGoalSubscriber sub =
        new TouchGoalSubscriber(
            touchTable,
            16.541,
            8.069,
            FieldCoordinateSystem.CENTER_RED,
            0.0,
            received::add,
            () -> {})) {
      // Only bump seqNum without ever publishing x/y -> must reject as non-finite, not drive to 0,0
      touchTable.getEntry(TouchGoalSubscriber.KEY_SEQ_NUM).setInteger(1L);
      assertEquals(PollStatus.REJECTED_NON_FINITE, sub.poll());
      assertTrue(received.isEmpty());
    }
  }

  @Test
  void blueWallCoordinateSystemEnforcesZeroToLengthBounds() {
    List<Pose2d> received = new ArrayList<>();
    try (TouchGoalSubscriber sub =
        new TouchGoalSubscriber(
            touchTable,
            16.541,
            8.069,
            FieldCoordinateSystem.BLUE_WALL,
            0.0,
            received::add,
            () -> {})) {
      assertFalse(sub.isWithinFieldBounds(-0.1, 2.0));
      assertFalse(sub.isWithinFieldBounds(2.0, -0.1));
      assertTrue(sub.isWithinFieldBounds(0.0, 0.0));
      assertTrue(sub.isWithinFieldBounds(16.541, 8.069));

      // Negative coordinates rejected in BLUE_WALL
      publishGoal(-1.0, 2.0, 0.0, 1L);
      assertEquals(PollStatus.REJECTED_OUT_OF_BOUNDS, sub.poll());
      assertTrue(received.isEmpty());

      // Positive coordinates inside [0, L] x [0, W] accepted
      publishGoal(12.5, 4.0, 180.0, 2L);
      assertEquals(PollStatus.GOAL_ACCEPTED, sub.poll());
      assertEquals(1, received.size());
      assertEquals(12.5, received.get(0).getX(), 1e-9);
    }
  }

  @Test
  void cancelSeqDeduplicatesAndTakesPriorityOverSimultaneousGoal() {
    List<Pose2d> received = new ArrayList<>();
    AtomicInteger cancels = new AtomicInteger();

    try (TouchGoalSubscriber sub =
        new TouchGoalSubscriber(
            touchTable,
            16.541,
            8.069,
            FieldCoordinateSystem.CENTER_RED,
            0.0,
            received::add,
            cancels::incrementAndGet)) {

      // Normal goal first
      publishGoal(1.0, 1.0, 0.0, 1L);
      assertEquals(PollStatus.GOAL_ACCEPTED, sub.poll());
      assertEquals(1, received.size());

      // Bump cancelSeq=1 -> cancels once
      touchTable.getEntry(TouchGoalSubscriber.KEY_CANCEL_SEQ).setInteger(1L);
      assertEquals(PollStatus.CANCELED, sub.poll());
      assertEquals(1, cancels.get());
      assertEquals(1L, sub.getLastCancelSeq());
      assertEquals(1L, touchTable.getEntry(TouchGoalSubscriber.KEY_ACK_CANCEL_SEQ).getInteger(-1L));

      // Repeated or smaller cancelSeq -> NO_CHANGE
      assertEquals(PollStatus.NO_CHANGE, sub.poll());
      touchTable.getEntry(TouchGoalSubscriber.KEY_CANCEL_SEQ).setInteger(0L);
      assertEquals(PollStatus.NO_CHANGE, sub.poll());
      assertEquals(1, cancels.get());

      // Simultaneous new goal (seqNum=2) AND new cancel (cancelSeq=2): cancel must win and consume
      // seqNum=2 so the canceled goal does not fire on the next loop.
      publishGoal(2.0, 2.0, 45.0, 2L);
      touchTable.getEntry(TouchGoalSubscriber.KEY_CANCEL_SEQ).setInteger(2L);
      assertEquals(PollStatus.CANCELED, sub.poll());
      assertEquals(2, cancels.get());
      assertEquals(1, received.size());
      assertEquals(2L, sub.getLastSeqNum());

      // Next poll must remain NO_CHANGE (goal #2 was consumed by the cancel)
      assertEquals(PollStatus.NO_CHANGE, sub.poll());
      assertEquals(1, received.size());

      // Subsequent seqNum=3 works normally again
      publishGoal(3.0, -1.0, -90.0, 3L);
      assertEquals(PollStatus.GOAL_ACCEPTED, sub.poll());
      assertEquals(2, received.size());
    }
  }

  @Test
  void syncToCurrentSequencesIgnoresPreExistingCounters() {
    publishGoal(1.0, 1.0, 0.0, 10L);
    touchTable.getEntry(TouchGoalSubscriber.KEY_CANCEL_SEQ).setInteger(4L);

    List<Pose2d> received = new ArrayList<>();
    AtomicInteger cancels = new AtomicInteger();
    try (TouchGoalSubscriber sub =
        new TouchGoalSubscriber(
            touchTable,
            16.541,
            8.069,
            FieldCoordinateSystem.CENTER_RED,
            0.0,
            received::add,
            cancels::incrementAndGet)) {
      sub.syncToCurrentSequences();
      assertEquals(PollStatus.NO_CHANGE, sub.poll());
      assertTrue(received.isEmpty());
      assertEquals(0, cancels.get());

      publishGoal(1.5, -0.5, 15.0, 11L);
      assertEquals(PollStatus.GOAL_ACCEPTED, sub.poll());
      assertEquals(1, received.size());
    }
  }

  @Test
  void forMotionControllerTriggersUnflippedFieldPosePathfindAndStopsOnCancel() {
    NavGrid grid = new NavGrid(16.541, 8.069, 0.25, FieldCoordinateSystem.CENTER_RED);
    // Simulate Red alliance (shouldFlipAlliance = () -> true) to prove Tap-to-Go does NOT flip!
    MotionController controller =
        new MotionController(
            new BitSetThetaStarPathfinder(grid),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            new AllianceFlipper(16.541, 8.069, FlipMode.ROTATIONAL_180),
            () -> true);

    AtomicReference<Pose2d> robotPose =
        new AtomicReference<>(new Pose2d(-4.0, 0.0, new Rotation2d()));
    AtomicReference<ChassisVelocities> speeds =
        new AtomicReference<>(new ChassisVelocities(0.5, 0.0, 0.0));
    DriveInterface drive = new DriveInterface(robotPose::get, speeds::get, speeds::set);

    try (TouchGoalSubscriber sub =
        TouchGoalSubscriber.forMotionController(
            touchTable,
            controller,
            drive,
            MotionConstraints.defaultSwerve(),
            16.541,
            8.069,
            FieldCoordinateSystem.CENTER_RED,
            0.0)) {

      // Send physical Red-side target (-1.5, 1.25, 30 deg). Must NOT be flipped to (+1.5, -1.25).
      publishGoal(-1.5, 1.25, 30.0, 1L);
      assertEquals(PollStatus.GOAL_ACCEPTED, sub.poll());
      assertEquals(MotionState.FOLLOWING_POLYLINE, controller.getState());
      assertEquals(-1.5, controller.getActiveGoal().getX(), 1e-9);
      assertEquals(1.25, controller.getActiveGoal().getY(), 1e-9);
      assertEquals(30.0, controller.getActiveGoal().getRotation().getDegrees(), 1e-9);

      ChassisVelocities cmd = controller.update(robotPose.get(), 0.02);
      assertTrue(Math.hypot(cmd.vx, cmd.vy) > 0.0);

      // Cancel via NT4 cancelSeq -> controller goes IDLE and drive receives zero velocities
      touchTable.getEntry(TouchGoalSubscriber.KEY_CANCEL_SEQ).setInteger(1L);
      assertEquals(PollStatus.CANCELED, sub.poll());
      assertEquals(MotionState.IDLE, controller.getState());
      assertEquals(0.0, speeds.get().vx, 1e-9);
      assertEquals(0.0, speeds.get().vy, 1e-9);
      assertEquals(0.0, speeds.get().omega, 1e-9);
    }
  }

  @Test
  void rejectsInvalidConstructorMargin() {
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new TouchGoalSubscriber(
                touchTable,
                10.0,
                6.0,
                FieldCoordinateSystem.CENTER_RED,
                3.5,
                pose -> {},
                () -> {}));
  }

  @Test
  void ignoresStaleRetainedGoalAndCancelOnStartupWithoutManualSync() {
    // Simulate retained NT4 keys left over from a previous session before robot boot.
    touchTable.getDoubleTopic(TouchGoalSubscriber.KEY_X).setRetained(true);
    touchTable.getDoubleTopic(TouchGoalSubscriber.KEY_Y).setRetained(true);
    touchTable.getDoubleTopic(TouchGoalSubscriber.KEY_HEADING_DEG).setRetained(true);
    touchTable.getIntegerTopic(TouchGoalSubscriber.KEY_SEQ_NUM).setRetained(true);
    touchTable.getIntegerTopic(TouchGoalSubscriber.KEY_CANCEL_SEQ).setRetained(true);
    publishGoal(2.5, -1.25, 45.0, 17L);
    touchTable.getEntry(TouchGoalSubscriber.KEY_CANCEL_SEQ).setInteger(6L);

    List<Pose2d> received = new ArrayList<>();
    AtomicInteger cancels = new AtomicInteger();

    try (TouchGoalSubscriber sub =
        new TouchGoalSubscriber(
            touchTable,
            16.541,
            8.069,
            FieldCoordinateSystem.CENTER_RED,
            0.0,
            received::add,
            cancels::incrementAndGet)) {

      // Must NOT fire stale retained goal or cancel on boot without calling syncToCurrentSequences.
      assertEquals(17L, sub.getLastSeqNum());
      assertEquals(6L, sub.getLastCancelSeq());
      assertEquals(17L, touchTable.getEntry(TouchGoalSubscriber.KEY_ACK_SEQ).getInteger(-1L));
      assertEquals(6L, touchTable.getEntry(TouchGoalSubscriber.KEY_ACK_CANCEL_SEQ).getInteger(-1L));
      assertEquals(
          "CENTER_RED",
          touchTable.getEntry(TouchGoalSubscriber.KEY_COORDINATE_SYSTEM).getString(""));
      assertEquals(PollStatus.NO_CHANGE, sub.poll());
      assertTrue(received.isEmpty());
      assertEquals(0, cancels.get());

      // Repeated or lower counters still ignored.
      publishGoal(1.0, 0.0, 0.0, 17L);
      assertEquals(PollStatus.NO_CHANGE, sub.poll());
      assertTrue(received.isEmpty());

      // Only a fresh strictly higher seqNum fires after boot.
      publishGoal(-2.0, 1.5, -90.0, 18L);
      assertEquals(PollStatus.GOAL_ACCEPTED, sub.poll());
      assertEquals(1, received.size());
      assertEquals(-2.0, received.get(0).getX(), 1e-9);
      assertEquals(1.5, received.get(0).getY(), 1e-9);
      assertEquals(-90.0, received.get(0).getRotation().getDegrees(), 1e-9);

      // Fresh strictly higher cancelSeq fires cleanly.
      touchTable.getEntry(TouchGoalSubscriber.KEY_CANCEL_SEQ).setInteger(7L);
      assertEquals(PollStatus.CANCELED, sub.poll());
      assertEquals(1, cancels.get());
    }
  }

  @Test
  void syncToCurrentSequencesSuppressesDisabledPeriodTapsAndPublishesBaselines() {
    List<Pose2d> received = new ArrayList<>();
    AtomicInteger cancels = new AtomicInteger();

    try (TouchGoalSubscriber sub =
        new TouchGoalSubscriber(
            touchTable,
            16.541,
            8.069,
            FieldCoordinateSystem.CENTER_RED,
            0.0,
            received::add,
            cancels::incrementAndGet)) {
      // Simulate taps arriving while the robot is disabled (poll() not yet called).
      publishGoal(3.0, 1.0, 0.0, 5L);
      touchTable.getEntry(TouchGoalSubscriber.KEY_CANCEL_SEQ).setInteger(2L);

      // On teleopInit(), syncing adopts counters and updates published acks without firing.
      sub.syncToCurrentSequences();
      assertEquals(5L, touchTable.getEntry(TouchGoalSubscriber.KEY_ACK_SEQ).getInteger(-1L));
      assertEquals(2L, touchTable.getEntry(TouchGoalSubscriber.KEY_ACK_CANCEL_SEQ).getInteger(-1L));
      assertEquals(PollStatus.NO_CHANGE, sub.poll());
      assertTrue(received.isEmpty());
      assertEquals(0, cancels.get());

      publishGoal(1.0, -1.0, 30.0, 6L);
      assertEquals(PollStatus.GOAL_ACCEPTED, sub.poll());
      assertEquals(1, received.size());
    }
  }

  @Test
  void blueWallForMotionControllerPublishesFrameAndValidatesBounds() {
    NavGrid grid = new NavGrid(16.541, 8.069, 0.25, FieldCoordinateSystem.BLUE_WALL);
    MotionController controller =
        new MotionController(
            new BitSetThetaStarPathfinder(grid),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            new AllianceFlipper(
                16.541, 8.069, FlipMode.ROTATIONAL_180, FieldCoordinateSystem.BLUE_WALL),
            () -> true);

    AtomicReference<Pose2d> robotPose =
        new AtomicReference<>(new Pose2d(2.0, 4.0, new Rotation2d()));
    AtomicReference<ChassisVelocities> speeds =
        new AtomicReference<>(new ChassisVelocities(0.0, 0.0, 0.0));
    DriveInterface drive = new DriveInterface(robotPose::get, speeds::get, speeds::set);

    try (TouchGoalSubscriber sub =
        TouchGoalSubscriber.forMotionController(
            touchTable,
            controller,
            drive,
            MotionConstraints.defaultSwerve(),
            grid.getFieldLengthMeters(),
            grid.getFieldWidthMeters(),
            grid.getCoordinateSystem(),
            0.0)) {
      assertEquals(
          "BLUE_WALL",
          touchTable.getEntry(TouchGoalSubscriber.KEY_COORDINATE_SYSTEM).getString(""));

      // CENTER_RED negative coordinate must be rejected when robot uses BLUE_WALL.
      publishGoal(-1.5, 1.0, 0.0, 1L);
      assertEquals(PollStatus.REJECTED_OUT_OF_BOUNDS, sub.poll());
      assertEquals(MotionState.IDLE, controller.getState());

      // Valid BLUE_WALL physical pose must not be alliance-flipped even when
      // shouldFlipAlliance=true.
      publishGoal(12.25, 5.5, 135.0, 2L);
      assertEquals(PollStatus.GOAL_ACCEPTED, sub.poll());
      assertEquals(MotionState.FOLLOWING_POLYLINE, controller.getState());
      assertEquals(12.25, controller.getActiveGoal().getX(), 1e-9);
      assertEquals(5.5, controller.getActiveGoal().getY(), 1e-9);
      assertEquals(135.0, controller.getActiveGoal().getRotation().getDegrees(), 1e-9);
    }
  }

  @Test
  void steadyStatePeriodicPollingRemainsStableOverLongLoop() {
    List<Pose2d> received = new ArrayList<>();
    AtomicInteger cancels = new AtomicInteger();

    try (TouchGoalSubscriber sub =
        new TouchGoalSubscriber(
            touchTable,
            16.541,
            8.069,
            FieldCoordinateSystem.CENTER_RED,
            0.0,
            received::add,
            cancels::incrementAndGet)) {
      publishGoal(1.0, 0.5, 0.0, 1L);
      assertEquals(PollStatus.GOAL_ACCEPTED, sub.poll());

      for (int i = 0; i < 10_000; i++) {
        assertEquals(PollStatus.NO_CHANGE, sub.poll());
      }
      assertEquals(1, received.size());
      assertEquals(0, cancels.get());
    }
  }
}
