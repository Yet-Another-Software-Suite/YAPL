// Copyright (c) 2026 Yet Another Pathing Library (YAPL) Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.nav;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class DynamicPathFollowerTest {

  @Test
  void smoothlyRampsVelocityToZeroAtFinalGoalWithoutChatter() {
    NavGrid grid = new NavGrid(16.54, 8.21, 0.25);
    DynamicPathFollower follower = new DynamicPathFollower(grid);

    // At 0.40 m from final goal with holdAtGoal=true, speed ramps smoothly below cruise floor
    ChassisVelocities nearVel =
        follower.computeVelocity(
            new Translation2d(2.00, 4.00), new Translation2d(2.40, 4.00), List.of(), 0.02, true);
    double nearSpeed = Math.hypot(nearVel.vx, nearVel.vy);
    assertTrue(nearSpeed > 0.5 && nearSpeed < 1.5, "Expected smooth ramp speed, got " + nearSpeed);

    // Inside 0.16 m goal tolerance, velocity stops cleanly at 0.0 m/s
    ChassisVelocities stopVel =
        follower.computeVelocity(
            new Translation2d(2.30, 4.00), new Translation2d(2.40, 4.00), List.of(), 0.04, true);
    assertEquals(0.0, Math.hypot(stopVel.vx, stopVel.vy), 1e-6);
  }

  @Test
  void replansAroundStaticObstacleAndAppliesSoftYieldCbfAroundDynamicOpponent() {
    NavGrid grid = new NavGrid(16.54, 8.21, 0.25);
    grid.addStaticRect(4.0, 3.3, 5.2, 4.8, 0.36);
    DynamicPathFollower follower = new DynamicPathFollower(grid);

    ChassisVelocities v =
        follower.computeVelocity(
            new Translation2d(2.2, 4.0),
            new Translation2d(8.0, 4.0),
            List.of(new Translation2d(3.2, 4.2)),
            0.02,
            false);

    assertTrue(follower.getTotalReplans() >= 1);
    assertTrue(follower.getActiveWaypoints().size() >= 2);
    assertTrue(
        Math.hypot(v.vx, v.vy) > 0.5, "Robot should keep moving smoothly via soft-yield CBF");
  }

  @Test
  void triggersUnstuckEscapeTargetWhenProgressStallsAndResetsCleanly() {
    NavGrid grid = new NavGrid(16.54, 8.21, 0.25);
    DynamicPathFollower follower = new DynamicPathFollower(grid);
    Translation2d stuckPos = new Translation2d(2.5, 5.5);
    Translation2d farGoal = new Translation2d(9.0, 5.5);

    follower.computeVelocity(stuckPos, farGoal, List.of(), 0.0, false);
    follower.computeVelocity(stuckPos, farGoal, List.of(), 1.0, false);

    assertTrue(
        follower.getAlternatePathReplans() >= 1,
        "Progress watchdog should trigger escape replan after stuckWindowSec");

    follower.reset();
    assertEquals(0, follower.getTotalReplans());
    assertEquals(0, follower.getAlternatePathReplans());
  }
}
