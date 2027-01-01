// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import java.util.Objects;
import org.wpilib.math.geometry.Pose2d;

/**
 * Orders dynamic goal updates and cancels, such as those received over NT4.
 *
 * <p>The publisher numbers its goals ({@code goalSeq}) and cancels ({@code cancelSeq}) from one
 * shared counter that only goes up and starts at 1. A goal is accepted only if it is newer than
 * every goal seen before it and newer than the latest cancel. A cancel aborts every goal with
 * {@code goalSeq <= cancelSeq}, including goals that have not arrived yet. Numbers below 1 are
 * ignored, so an NT4 default of 0 means "nothing published".
 *
 * <p>Each accepted goal carries a {@link GoalFrame}, which says whether it may still be alliance
 * flipped. Use {@link #toBlueAllianceGoal} before passing the goal to {@link MotionController} so a
 * goal is never flipped twice.
 *
 * <p>In each loop, call {@link #offerCancel} before {@link #offerGoal}. Read a goal's pose, sequence
 * number and frame from one NT4 value, so that they cannot come from different updates.
 *
 * <p>The offer methods do not allocate. This class is not thread-safe: use it from one thread.
 */
public final class MonotonicGoalSequenceGuard {
  /** How the publisher wrote a goal pose. */
  public enum GoalFrame {
    /** Written for the Blue alliance. It must be flipped when the robot is on Red. */
    BLUE_ALLIANCE,
    /** The exact field position to drive to. It must never be flipped. */
    FIELD_ABSOLUTE
  }

  /** Result of {@link #offerGoal}. */
  public enum GoalDecision {
    /** The goal is new and is now the active goal. Start it. */
    ACCEPTED,
    /** Same number as the latest goal. Dropped. */
    DUPLICATE,
    /** Older than the latest goal. Dropped. */
    OUT_OF_ORDER,
    /** A cancel already covers this goal. Dropped. */
    CANCELLED,
    /** The number is below 1 or the frame tag is missing. Dropped. */
    INVALID
  }

  /** Result of {@link #offerCancel}. */
  public enum CancelDecision {
    /** The active goal is now stale. Stop driving to it. */
    ABORT_ACTIVE_GOAL,
    /** The cancel is new but does not cover an active goal. */
    RECORDED,
    /** The cancel is repeated, old or below 1. */
    IGNORED
  }

  private long lastGoalSeq;
  private long lastCancelSeq;
  private boolean goalActive;
  private GoalFrame activeFrame;

  /**
   * Offers a goal update.
   *
   * @param goalSeq sequence number of the goal
   * @param frame how the goal pose was written, or {@code null} if the packet had no usable tag
   * @return {@link GoalDecision#ACCEPTED} if the caller should start this goal
   */
  public GoalDecision offerGoal(long goalSeq, GoalFrame frame) {
    if (goalSeq < 1 || frame == null) {
      return GoalDecision.INVALID;
    }
    if (goalSeq == lastGoalSeq) {
      return GoalDecision.DUPLICATE;
    }
    if (goalSeq < lastGoalSeq) {
      return GoalDecision.OUT_OF_ORDER;
    }
    lastGoalSeq = goalSeq;
    if (lastCancelSeq >= goalSeq) {
      goalActive = false;
      return GoalDecision.CANCELLED;
    }
    goalActive = true;
    activeFrame = frame;
    return GoalDecision.ACCEPTED;
  }

  /**
   * Offers a cancel.
   *
   * @param cancelSeq sequence number of the cancel
   * @return {@link CancelDecision#ABORT_ACTIVE_GOAL} if the caller should stop the active goal
   */
  public CancelDecision offerCancel(long cancelSeq) {
    if (cancelSeq < 1 || cancelSeq <= lastCancelSeq) {
      return CancelDecision.IGNORED;
    }
    lastCancelSeq = cancelSeq;
    if (goalActive && cancelSeq >= lastGoalSeq) {
      goalActive = false;
      return CancelDecision.ABORT_ACTIVE_GOAL;
    }
    return CancelDecision.RECORDED;
  }

  /**
   * Returns the active goal in the form {@link MotionController} expects: a Blue-alliance pose that
   * it flips when the robot is on Red.
   *
   * <p>A {@link GoalFrame#FIELD_ABSOLUTE} goal on Red is flipped here, so that the controller's flip
   * restores it. That case creates a new pose; all others return {@code goal} itself.
   *
   * @param goal pose from the packet that was just accepted
   * @param onRedAlliance the same answer the controller's {@code shouldFlipAlliance} gives
   * @param flipper the same flipper the controller uses
   * @throws IllegalStateException if there is no active goal
   */
  public Pose2d toBlueAllianceGoal(Pose2d goal, boolean onRedAlliance, AllianceFlipper flipper) {
    Objects.requireNonNull(goal, "goal must not be null");
    Objects.requireNonNull(flipper, "flipper must not be null");
    if (!goalActive) {
      throw new IllegalStateException("There is no active goal");
    }
    return onRedAlliance && activeFrame == GoalFrame.FIELD_ABSOLUTE ? flipper.flip(goal) : goal;
  }

  /** Returns whether an accepted goal has not been cancelled. */
  public boolean isGoalActive() {
    return goalActive;
  }

  /** Returns the newest goal number seen, or 0 if there is none. */
  public long lastGoalSeq() {
    return lastGoalSeq;
  }

  /** Returns the newest cancel number seen, or 0 if there is none. */
  public long lastCancelSeq() {
    return lastCancelSeq;
  }

  /**
   * Forgets all goals and cancels. Call this only when the publisher has restarted its counter,
   * because values still held by NT4 are accepted again afterwards.
   */
  public void reset() {
    lastGoalSeq = 0;
    lastCancelSeq = 0;
    goalActive = false;
    activeFrame = null;
  }
}
