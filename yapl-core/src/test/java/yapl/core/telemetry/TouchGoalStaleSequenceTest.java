// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.telemetry;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;

import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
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

/** A stale Tap-to-Go packet must not disturb the controller that is driving to a newer goal. */
final class TouchGoalStaleSequenceTest {
  private static final double DT = 0.02;

  /** One simulated robot driven by its own controller and NT4 instance. */
  private static final class Rig implements AutoCloseable {
    final NetworkTableInstance nt = NetworkTableInstance.create();
    final NetworkTable table = nt.getTable(TouchGoalSubscriber.DEFAULT_TABLE_PATH);
    final AtomicReference<Pose2d> pose =
        new AtomicReference<>(new Pose2d(-4.0, 0.0, new Rotation2d()));
    final AtomicReference<ChassisVelocities> speeds =
        new AtomicReference<>(new ChassisVelocities());
    final MotionController controller =
        new MotionController(
            new BitSetThetaStarPathfinder(
                new NavGrid(16.541, 8.069, 0.25, FieldCoordinateSystem.CENTER_RED)),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            new AllianceFlipper(16.541, 8.069, FlipMode.ROTATIONAL_180),
            () -> false);
    final TouchGoalSubscriber sub =
        TouchGoalSubscriber.forMotionController(
            table,
            controller,
            new DriveInterface(pose::get, speeds::get, speeds::set),
            MotionConstraints.defaultSwerve(),
            16.541,
            8.069,
            FieldCoordinateSystem.CENTER_RED,
            0.0);

    void publish(double x, double y, long seq) {
      table.getEntry(TouchGoalSubscriber.KEY_X).setDouble(x);
      table.getEntry(TouchGoalSubscriber.KEY_Y).setDouble(y);
      table.getEntry(TouchGoalSubscriber.KEY_HEADING_DEG).setDouble(0.0);
      table.getEntry(TouchGoalSubscriber.KEY_SEQ_NUM).setInteger(seq);
    }

    void step() {
      ChassisVelocities cmd = controller.update(pose.get(), DT);
      speeds.set(cmd);
      Pose2d p = pose.get();
      pose.set(
          new Pose2d(
              p.getX() + cmd.vx * DT,
              p.getY() + cmd.vy * DT,
              p.getRotation().plus(new Rotation2d(cmd.omega * DT))));
    }

    @Override
    public void close() {
      sub.close();
      nt.close();
    }
  }

  @ParameterizedTest
  @ValueSource(longs = {-1L, 0L, 1L, 6L, 7L})
  void stalePacketLeavesMotionIdenticalToARunWithoutIt(long staleSeq) {
    try (Rig disturbed = new Rig();
        Rig control = new Rig()) {
      for (Rig rig : new Rig[] {disturbed, control}) {
        rig.publish(3.0, 1.0, 7L);
        assertEquals(PollStatus.GOAL_ACCEPTED, rig.sub.poll());
        for (int i = 0; i < 25; i++) {
          rig.step();
        }
      }
      Pose2d goalBefore = disturbed.controller.getActiveGoal();
      assertEquals(MotionState.FOLLOWING_POLYLINE, disturbed.controller.getState());

      disturbed.publish(-7.0, -3.0, staleSeq);
      for (int i = 0; i < 50; i++) {
        assertEquals(PollStatus.NO_CHANGE, disturbed.sub.poll());
        disturbed.step();
        control.step();
        assertSame(goalBefore, disturbed.controller.getActiveGoal());
        assertEquals(control.controller.getState(), disturbed.controller.getState());
        assertEquals(control.speeds.get().vx, disturbed.speeds.get().vx);
        assertEquals(control.speeds.get().vy, disturbed.speeds.get().vy);
        assertEquals(control.speeds.get().omega, disturbed.speeds.get().omega);
      }
      assertEquals(7L, disturbed.sub.getLastSeqNum());
      assertEquals(3.0, disturbed.sub.getLastAcceptedGoal().orElseThrow().getX(), 1e-9);
      assertEquals(7L, disturbed.table.getEntry(TouchGoalSubscriber.KEY_ACK_SEQ).getInteger(-1L));
    }
  }

  @Test
  void newerPacketAfterAStaleOneStillRetargets() {
    try (Rig rig = new Rig()) {
      rig.publish(3.0, 1.0, 7L);
      assertEquals(PollStatus.GOAL_ACCEPTED, rig.sub.poll());
      rig.publish(-7.0, -3.0, 6L);
      assertEquals(PollStatus.NO_CHANGE, rig.sub.poll());
      rig.publish(2.0, -1.0, 8L);
      assertEquals(PollStatus.GOAL_ACCEPTED, rig.sub.poll());
      assertEquals(2.0, rig.controller.getActiveGoal().getX(), 1e-9);
      assertEquals(-1.0, rig.controller.getActiveGoal().getY(), 1e-9);
    }
  }
}
