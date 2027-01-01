// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.sun.management.ThreadMXBean;
import java.lang.management.ManagementFactory;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yapl.core.AllianceFlipper.FlipMode;
import yapl.core.MonotonicGoalSequenceGuard.CancelDecision;
import yapl.core.MonotonicGoalSequenceGuard.GoalDecision;
import yapl.core.MonotonicGoalSequenceGuard.GoalFrame;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.safety.CbfObstacleFilter;

class YaplGoalSequenceGuardTest {
  private static final GoalFrame BLUE = GoalFrame.BLUE_ALLIANCE;
  private static final GoalFrame ABSOLUTE = GoalFrame.FIELD_ABSOLUTE;

  private final MonotonicGoalSequenceGuard guard = new MonotonicGoalSequenceGuard();
  private final AllianceFlipper flipper =
      new AllianceFlipper(16.541, 8.069, FlipMode.ROTATIONAL_180);

  @Test
  void dropsDuplicateAndOutOfOrderGoals() {
    assertEquals(GoalDecision.ACCEPTED, guard.offerGoal(5, BLUE));
    assertEquals(GoalDecision.DUPLICATE, guard.offerGoal(5, BLUE));
    assertEquals(GoalDecision.OUT_OF_ORDER, guard.offerGoal(4, BLUE));
    assertEquals(5, guard.lastGoalSeq());
    assertTrue(guard.isGoalActive());
    assertEquals(GoalDecision.ACCEPTED, guard.offerGoal(9, BLUE));
    assertEquals(9, guard.lastGoalSeq());
  }

  @Test
  void invalidPacketsDoNotConsumeSequenceNumbers() {
    assertEquals(GoalDecision.INVALID, guard.offerGoal(0, BLUE));
    assertEquals(GoalDecision.INVALID, guard.offerGoal(-1, BLUE));
    assertEquals(GoalDecision.INVALID, guard.offerGoal(3, null));
    assertEquals(CancelDecision.IGNORED, guard.offerCancel(0));
    assertEquals(CancelDecision.IGNORED, guard.offerCancel(-1));
    assertFalse(guard.isGoalActive());
    assertEquals(GoalDecision.ACCEPTED, guard.offerGoal(3, BLUE));
  }

  @Test
  void cancelAtOrAboveGoalSeqAbortsOnce() {
    guard.offerGoal(5, BLUE);
    assertEquals(CancelDecision.ABORT_ACTIVE_GOAL, guard.offerCancel(5));
    assertFalse(guard.isGoalActive());
    assertEquals(CancelDecision.IGNORED, guard.offerCancel(5));
    assertEquals(GoalDecision.DUPLICATE, guard.offerGoal(5, BLUE));
    assertFalse(guard.isGoalActive());

    guard.offerGoal(6, BLUE);
    assertEquals(CancelDecision.ABORT_ACTIVE_GOAL, guard.offerCancel(8));
    assertFalse(guard.isGoalActive());
  }

  @Test
  void olderCancelLeavesNewerGoalActive() {
    guard.offerGoal(10, BLUE);
    assertEquals(CancelDecision.RECORDED, guard.offerCancel(7));
    assertTrue(guard.isGoalActive());
    assertEquals(CancelDecision.IGNORED, guard.offerCancel(6));
    assertEquals(7, guard.lastCancelSeq());
  }

  @Test
  void cancelThatArrivesFirstDropsTheLateGoal() {
    assertEquals(CancelDecision.RECORDED, guard.offerCancel(8));
    assertEquals(GoalDecision.CANCELLED, guard.offerGoal(7, BLUE));
    assertEquals(GoalDecision.CANCELLED, guard.offerGoal(8, BLUE));
    assertFalse(guard.isGoalActive());
    assertEquals(GoalDecision.ACCEPTED, guard.offerGoal(9, BLUE));
  }

  @Test
  void resetAcceptsARestartedCounter() {
    guard.offerGoal(100, BLUE);
    guard.offerCancel(101);
    guard.reset();
    assertEquals(0, guard.lastGoalSeq());
    assertEquals(0, guard.lastCancelSeq());
    assertFalse(guard.isGoalActive());
    assertEquals(GoalDecision.ACCEPTED, guard.offerGoal(1, BLUE));
  }

  @Test
  void droppedPacketCannotChangeTheActiveFrameTag() {
    Pose2d goal = new Pose2d(2.0, 1.0, new Rotation2d());
    guard.offerGoal(5, BLUE);
    guard.offerGoal(5, ABSOLUTE);
    guard.offerGoal(4, ABSOLUTE);
    assertSame(goal, guard.toBlueAllianceGoal(goal, true, flipper));
  }

  @Test
  void noActiveGoalCannotBeConverted() {
    Pose2d goal = new Pose2d();
    assertThrows(IllegalStateException.class, () -> guard.toBlueAllianceGoal(goal, false, flipper));
    guard.offerGoal(1, BLUE);
    guard.offerCancel(1);
    assertThrows(IllegalStateException.class, () -> guard.toBlueAllianceGoal(goal, false, flipper));
  }

  @Test
  void controllerFlipsEachFrameExactlyOnceOrNotAtAll() {
    Pose2d goal = new Pose2d(3.0, 1.5, Rotation2d.fromDegrees(30.0));
    long seq = 0;
    for (boolean onRed : new boolean[] {false, true}) {
      MotionController controller =
          new MotionController(
              new BitSetThetaStarPathfinder(new NavGrid(16.541, 8.069, 0.25)),
              PolylineFollower.defaultSwerve(),
              PolarDriveToPose.defaultSwerve(),
              CbfObstacleFilter.defaultFilter(),
              flipper,
              () -> onRed);
      for (GoalFrame frame : GoalFrame.values()) {
        assertEquals(GoalDecision.ACCEPTED, guard.offerGoal(++seq, frame));
        controller.startDriveToPose(
            new Pose2d(),
            guard.toBlueAllianceGoal(goal, onRed, flipper),
            MotionConstraints.defaultSwerve());

        Pose2d expected = onRed && frame == BLUE ? flipper.flip(goal) : goal;
        Pose2d actual = controller.getActiveGoal();
        assertEquals(expected.getX(), actual.getX(), 1e-9);
        assertEquals(expected.getY(), actual.getY(), 1e-9);
        assertEquals(0.0, expected.getRotation().minus(actual.getRotation()).getRadians(), 1e-9);
      }
    }
  }

  @Test
  void offeringPacketsDoesNotAllocate() {
    ThreadMXBean threads = (ThreadMXBean) ManagementFactory.getThreadMXBean();
    runPackets(1, 20_000);

    long before = threads.getCurrentThreadAllocatedBytes();
    runPackets(20_001, 100_000);
    long allocated = threads.getCurrentThreadAllocatedBytes() - before;

    // One object per loop would be over 1 MB. The margin covers JVM bookkeeping.
    assertTrue(allocated < 50_000, "allocated bytes: " + allocated);
  }

  private void runPackets(long firstSeq, int count) {
    for (long seq = firstSeq; seq < firstSeq + count; seq++) {
      guard.offerGoal(seq, BLUE);
      guard.offerGoal(seq, BLUE);
      guard.offerGoal(seq - 1, ABSOLUTE);
      guard.offerCancel(seq);
    }
  }
}
