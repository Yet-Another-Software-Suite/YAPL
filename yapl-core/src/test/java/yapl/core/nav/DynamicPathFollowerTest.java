// Copyright (c) 2026 Yet Another Software Suite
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
            new Translation2d(6.27, 0.105), new Translation2d(5.87, 0.105), List.of(), 0.02, true);
    double nearSpeed = Math.hypot(nearVel.vx, nearVel.vy);
    assertTrue(nearSpeed > 0.5 && nearSpeed < 1.5, "Expected smooth ramp speed, got " + nearSpeed);

    // Inside 0.16 m goal tolerance, velocity stops cleanly at 0.0 m/s
    ChassisVelocities stopVel =
        follower.computeVelocity(
            new Translation2d(5.97, 0.105), new Translation2d(5.87, 0.105), List.of(), 0.04, true);
    assertEquals(0.0, Math.hypot(stopVel.vx, stopVel.vy), 1e-6);
  }

  @Test
  void replansAroundStaticObstacleAndAppliesSoftYieldCbfAroundDynamicOpponent() {
    NavGrid grid = new NavGrid(16.54, 8.21, 0.25);
    grid.addStaticRect(3.07, -0.695, 4.27, 0.805, 0.36);
    DynamicPathFollower follower = new DynamicPathFollower(grid);

    ChassisVelocities v =
        follower.computeVelocity(
            new Translation2d(6.07, 0.105),
            new Translation2d(0.27, 0.105),
            List.of(new Translation2d(5.07, -0.095)),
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
    Translation2d stuckPos = new Translation2d(5.77, -1.395);
    Translation2d farGoal = new Translation2d(-0.73, -1.395);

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
