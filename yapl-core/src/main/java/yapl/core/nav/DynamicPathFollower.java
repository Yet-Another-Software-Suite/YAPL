// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.nav;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import org.wpilib.datalog.DataLog;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.MotionController.MotionState;
import yapl.core.safety.AttcCbfSafetyFilter;
import yapl.core.telemetry.PathingTelemetry;
import yapl.core.telemetry.TelemetryVerbosity;

/**
 * Stateful high-level path follower that combines {@link NavGrid}, {@link
 * BitSetThetaStarPathfinder}, {@link DynamicAvoidanceConfig}, and soft-yield {@link
 * AttcCbfSafetyFilter} into a single per-tick velocity command with smooth final-goal deceleration,
 * corridor-bypass hysteresis, and anti-stall escape recovery.
 *
 * <p>Positions are in the coordinate system of the {@link NavGrid}.
 */
public final class DynamicPathFollower {
  private final NavGrid navGrid;
  private final BitSetThetaStarPathfinder pathfinder;
  private final DynamicAvoidanceConfig avoidanceConfig;
  private final DynamicPathFollowerConfig followerConfig;
  private final AttcCbfSafetyFilter cbfFilter;

  private List<Translation2d> activeWaypoints = List.of();
  private int activeWaypointIdx = 1;
  private double lastReplanSec = -10.0;
  private int committedBypassSide = 0;
  private double bypassLockUntilSec = -10.0;
  private double lastProgressCheckSec = -1.0;
  private Translation2d lastProgressPos = null;
  private Translation2d escapeTarget = null;
  private double escapeUntilSec = -10.0;

  private int totalReplans = 0;
  private int alternatePathReplans = 0;
  private long totalReplanNanos = 0L;
  private Translation2d lastEgoPos = new Translation2d();
  private Translation2d lastGoalPos = new Translation2d();
  private ChassisVelocities lastCommandedVelocities = new ChassisVelocities(0.0, 0.0, 0.0);
  private PathingTelemetry telemetry = null;

  public DynamicPathFollower(NavGrid navGrid) {
    this(navGrid, DynamicAvoidanceConfig.defaults(), DynamicPathFollowerConfig.defaults());
  }

  public DynamicPathFollower(
      NavGrid navGrid,
      DynamicAvoidanceConfig avoidanceConfig,
      DynamicPathFollowerConfig followerConfig) {
    this.navGrid = Objects.requireNonNull(navGrid, "navGrid must not be null");
    this.avoidanceConfig =
        Objects.requireNonNull(avoidanceConfig, "avoidanceConfig must not be null");
    this.followerConfig = Objects.requireNonNull(followerConfig, "followerConfig must not be null");
    this.pathfinder = new BitSetThetaStarPathfinder(navGrid);
    this.cbfFilter = AttcCbfSafetyFilter.softYieldDefaults(followerConfig.maxLinearSpeedMps());
  }

  /**
   * Computes a field-relative translational {@link ChassisVelocities} command (with {@code omega =
   * 0}) toward {@code goalPos}, replanning dynamically around {@code otherRobots} and smoothly
   * ramping down at the final waypoint or when {@code holdAtGoal} is true.
   */
  public ChassisVelocities computeVelocity(
      Translation2d egoPos,
      Translation2d goalPos,
      List<Translation2d> otherRobots,
      double nowSec,
      boolean holdAtGoal) {
    Objects.requireNonNull(egoPos, "egoPos must not be null");
    Objects.requireNonNull(goalPos, "goalPos must not be null");
    this.lastEgoPos = egoPos;
    this.lastGoalPos = goalPos;
    List<Translation2d> obstacles = otherRobots == null ? List.of() : otherRobots;

    if (lastProgressPos == null) {
      lastProgressPos = egoPos;
      lastProgressCheckSec = nowSec;
    } else if ((nowSec - lastProgressCheckSec) >= avoidanceConfig.stuckWindowSec()) {
      double moved = egoPos.getDistance(lastProgressPos);
      if (!holdAtGoal
          && moved < avoidanceConfig.minProgressMeters()
          && egoPos.getDistance(goalPos) > 0.70) {
        committedBypassSide = committedBypassSide >= 0 ? -1 : 1;
        bypassLockUntilSec = nowSec + followerConfig.bypassCommitSec();
        // Positions here are measured from the field's low-X and low-Y walls.
        double minX = fieldMinX();
        double minY = fieldMinY();
        double egoX = egoPos.getX() - minX;
        double egoY = egoPos.getY() - minY;
        double midX = navGrid.getFieldLengthMeters() * 0.5;
        double midY = navGrid.getFieldWidthMeters() * 0.5;
        double escX =
            egoX < midX * 0.55
                ? Math.min(midX - 0.8, egoX + 2.2)
                : (egoX > midX * 1.45
                    ? Math.max(midX + 0.8, egoX - 2.2)
                    : (egoX < midX ? 2.65 : navGrid.getFieldLengthMeters() - 2.65));
        double escY = egoY >= midY ? midY * 0.60 : midY * 1.40;
        Translation2d rawEsc = new Translation2d(minX + escX, minY + escY);
        escapeTarget = navGrid.snapToNearestWalkable(rawEsc).orElse(rawEsc);
        escapeUntilSec = nowSec + avoidanceConfig.escapeDurationSec();
        lastReplanSec = -10.0;
        alternatePathReplans++;
      }
      lastProgressPos = egoPos;
      lastProgressCheckSec = nowSec;
    }

    Translation2d effectiveGoal =
        (escapeTarget != null && nowSec < escapeUntilSec) ? escapeTarget : goalPos;

    Translation2d blockingOpp = findBlockingObstacle(egoPos, obstacles);
    boolean pathBlocked = blockingOpp != null;
    boolean bypassLocked = nowSec < bypassLockUntilSec;
    boolean needsReplan =
        activeWaypoints.size() < 2
            || activeWaypointIdx >= activeWaypoints.size()
            || (pathBlocked && (nowSec - lastReplanSec) >= avoidanceConfig.replanCooldownSec())
            || activeWaypoints.get(activeWaypoints.size() - 1).getDistance(effectiveGoal)
                > followerConfig.goalDriftReplanMeters();

    if (needsReplan) {
      long t0 = System.nanoTime();
      Translation2d safeStart = navGrid.snapToNearestWalkable(egoPos).orElse(egoPos);
      Translation2d safeGoal = navGrid.snapToNearestWalkable(effectiveGoal).orElse(effectiveGoal);

      navGrid.clearDynamicObstacles();
      for (Translation2d opp : obstacles) {
        if (opp != null && opp.getDistance(safeStart) > 0.90 && opp.getDistance(safeGoal) > 0.90) {
          navGrid.addDynamicCircle(opp, avoidanceConfig.robotInflationMeters());
        }
      }

      if (pathBlocked && !bypassLocked) {
        double oppY = blockingOpp.getY() - fieldMinY();
        double northClearance = (navGrid.getFieldWidthMeters() - 0.80) - oppY;
        double southClearance = oppY - 0.80;
        if (committedBypassSide == 0) {
          committedBypassSide = northClearance >= southClearance ? 1 : -1;
        } else if ((committedBypassSide > 0 && northClearance < 1.1)
            || (committedBypassSide < 0 && southClearance < 1.1)) {
          committedBypassSide = -committedBypassSide;
        }
        bypassLockUntilSec = nowSec + followerConfig.bypassCommitSec();
        alternatePathReplans++;
      }

      Optional<List<Translation2d>> planned =
          pathfinder.findPathWithStaticFallback(safeStart, safeGoal, avoidanceConfig);
      List<Translation2d> resolved =
          planned.filter(p -> p.size() >= 2).orElse(List.of(safeStart, safeGoal));
      activeWaypoints = List.copyOf(resolved);
      activeWaypointIdx = Math.min(1, Math.max(0, activeWaypoints.size() - 1));
      lastReplanSec = nowSec;
      totalReplanNanos += (System.nanoTime() - t0);
      totalReplans++;
    }

    while (activeWaypointIdx < activeWaypoints.size() - 1
        && egoPos.getDistance(activeWaypoints.get(activeWaypointIdx))
            < followerConfig.waypointHandoffRadiusMeters()) {
      activeWaypointIdx++;
    }

    boolean atFinalWaypoint = activeWaypointIdx >= activeWaypoints.size() - 1;
    Translation2d activeTarget =
        atFinalWaypoint ? effectiveGoal : activeWaypoints.get(activeWaypointIdx);

    double dx = activeTarget.getX() - egoPos.getX();
    double dy = activeTarget.getY() - egoPos.getY();
    double distToWp = Math.hypot(dx, dy);

    double desiredSpeed;
    if (holdAtGoal || (atFinalWaypoint && distToWp < followerConfig.finalSlowdownRadiusMeters())) {
      desiredSpeed =
          distToWp > followerConfig.goalToleranceMeters()
              ? Math.min(
                  followerConfig.maxLinearSpeedMps(), distToWp * followerConfig.finalRampGain())
              : 0.0;
    } else {
      desiredSpeed =
          distToWp > 0.10
              ? Math.min(
                  followerConfig.maxLinearSpeedMps(),
                  Math.max(
                      followerConfig.minCruiseSpeedMps(),
                      distToWp * followerConfig.cruiseSpeedGain()))
              : 0.0;
    }

    double vxCmd = distToWp > 1e-4 ? (dx / distToWp) * desiredSpeed : 0.0;
    double vyCmd = distToWp > 1e-4 ? (dy / distToWp) * desiredSpeed : 0.0;

    if (!followerConfig.enableCbfFilter() || obstacles.isEmpty()) {
      lastCommandedVelocities = new ChassisVelocities(vxCmd, vyCmd, 0.0);
      return lastCommandedVelocities;
    }

    List<AttcCbfSafetyFilter.AdversarialObstacle> cbfObstacles = new ArrayList<>(obstacles.size());
    for (Translation2d opp : obstacles) {
      if (opp != null) {
        cbfObstacles.add(
            new AttcCbfSafetyFilter.AdversarialObstacle(
                opp,
                0.0,
                0.0,
                followerConfig.cbfObstacleRadiusMeters(),
                followerConfig.cbfMaxClosingSpeedMps(),
                followerConfig.cbfSlackMeters()));
      }
    }
    lastCommandedVelocities =
        cbfFilter.filter(egoPos, new ChassisVelocities(vxCmd, vyCmd, 0.0), cbfObstacles);
    return lastCommandedVelocities;
  }

  private double fieldMinX() {
    return navGrid.getCoordinateSystem().minX(navGrid.getFieldLengthMeters());
  }

  private double fieldMinY() {
    return navGrid.getCoordinateSystem().minY(navGrid.getFieldWidthMeters());
  }

  private Translation2d findBlockingObstacle(
      Translation2d egoPos, List<Translation2d> otherRobots) {
    if (activeWaypoints.size() < 2 || activeWaypointIdx >= activeWaypoints.size()) {
      return null;
    }
    Translation2d wp1 = activeWaypoints.get(activeWaypointIdx);
    Translation2d wp2 =
        (activeWaypointIdx + 1 < activeWaypoints.size())
            ? activeWaypoints.get(activeWaypointIdx + 1)
            : null;
    Translation2d closest = null;
    double bestDist = followerConfig.blockingCorridorRadiusMeters();
    for (Translation2d other : otherRobots) {
      if (other == null) {
        continue;
      }
      double d = distancePointToSegment(other, egoPos, wp1);
      if (wp2 != null) {
        d = Math.min(d, distancePointToSegment(other, wp1, wp2));
      }
      if (d < bestDist) {
        bestDist = d;
        closest = other;
      }
    }
    return closest;
  }

  private static double distancePointToSegment(Translation2d p, Translation2d a, Translation2d b) {
    double abx = b.getX() - a.getX();
    double aby = b.getY() - a.getY();
    double lenSq = abx * abx + aby * aby;
    if (lenSq < 1e-6) {
      return p.getDistance(a);
    }
    double t =
        Math.max(
            0.0,
            Math.min(1.0, ((p.getX() - a.getX()) * abx + (p.getY() - a.getY()) * aby) / lenSq));
    return Math.hypot(p.getX() - (a.getX() + t * abx), p.getY() - (a.getY() + t * aby));
  }

  /**
   * Configures YAMS-style NT4 telemetry publishing. Call {@link #updateTelemetry()} once per
   * loop from {@code periodic()} (Commands v2) or {@code robotPeriodic()} (Commands v3).
   */
  public DynamicPathFollower withTelemetry(String tableName, TelemetryVerbosity verbosity) {
    return withTelemetry(tableName, verbosity, null);
  }

  /** Configures YAMS-style NT4 + WPILib {@link DataLog} telemetry publishing. */
  public DynamicPathFollower withTelemetry(
      String tableName, TelemetryVerbosity verbosity, DataLog dataLog) {
    if (this.telemetry != null) {
      this.telemetry.close();
    }
    this.telemetry = new PathingTelemetry(tableName, verbosity, dataLog);
    return this;
  }

  public Optional<PathingTelemetry> getTelemetry() {
    return Optional.ofNullable(telemetry);
  }

  /** Publishes current path-follower state, poses, velocities, and replan metrics. */
  public void updateTelemetry() {
    if (telemetry == null) {
      return;
    }
    double distToGoal = lastEgoPos.getDistance(lastGoalPos);
    MotionState state =
        activeWaypoints.isEmpty()
            ? MotionState.IDLE
            : (distToGoal <= followerConfig.goalToleranceMeters()
                ? MotionState.ARRIVED
                : MotionState.FOLLOWING_POLYLINE);
    telemetry.publishSnapshot(
        state,
        new Pose2d(lastEgoPos, new Rotation2d()),
        new Pose2d(lastGoalPos, new Rotation2d()),
        lastCommandedVelocities,
        distToGoal,
        0.0,
        totalReplans,
        getAvgReplanMicros());
  }

  public List<Translation2d> getActiveWaypoints() {
    return activeWaypoints;
  }

  public int getActiveWaypointIndex() {
    return activeWaypointIdx;
  }

  public int getTotalReplans() {
    return totalReplans;
  }

  public int getAlternatePathReplans() {
    return alternatePathReplans;
  }

  public double getAvgReplanMicros() {
    return totalReplans == 0 ? 0.0 : (totalReplanNanos / 1000.0) / totalReplans;
  }

  public void forceReplan() {
    this.lastReplanSec = -10.0;
    this.activeWaypoints = List.of();
  }

  public void reset() {
    this.activeWaypoints = List.of();
    this.activeWaypointIdx = 1;
    this.lastReplanSec = -10.0;
    this.committedBypassSide = 0;
    this.bypassLockUntilSec = -10.0;
    this.lastProgressCheckSec = -1.0;
    this.lastProgressPos = null;
    this.escapeTarget = null;
    this.escapeUntilSec = -10.0;
    this.totalReplans = 0;
    this.alternatePathReplans = 0;
    this.totalReplanNanos = 0L;
  }
}
