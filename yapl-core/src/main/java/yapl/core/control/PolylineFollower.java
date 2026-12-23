// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.control;

import java.util.List;
import java.util.Objects;
import java.util.OptionalDouble;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.MotionConstraints;

/** Geometric polyline follower with projection-based {@code t_ratio} handoff. */
public final class PolylineFollower {
  private static final double MIN_SEGMENT_METERS = 1e-6;

  private final double translationKp;
  private final double crossTrackKp;
  private final double headingKp;
  private final double handoffRadiusMeters;

  private List<Translation2d> waypoints = List.of();
  private Rotation2d goalHeading = Rotation2d.ZERO;
  private int activeIndex;
  private double lastVx;
  private double lastVy;
  private double lastOmega;
  private double lastCrossTrackErrorMeters;

  public PolylineFollower(
      double translationKp, double crossTrackKp, double headingKp, double handoffRadiusMeters) {
    this.translationKp = translationKp;
    this.crossTrackKp = crossTrackKp;
    this.headingKp = headingKp;
    this.handoffRadiusMeters = Math.max(0.05, handoffRadiusMeters);
  }

  public static PolylineFollower defaultSwerve() {
    return new PolylineFollower(3.0, 2.5, 5.0, 0.35);
  }

  public void setPath(
      List<Translation2d> waypoints, Rotation2d goalHeading, ChassisVelocities initialSpeeds) {
    Objects.requireNonNull(waypoints, "waypoints must not be null");
    if (waypoints.size() < 2) {
      throw new IllegalArgumentException("waypoints must contain at least 2 points");
    }
    this.waypoints = List.copyOf(waypoints);
    this.goalHeading = Objects.requireNonNull(goalHeading, "goalHeading must not be null");
    this.activeIndex = 1;
    this.lastVx = initialSpeeds.vx;
    this.lastVy = initialSpeeds.vy;
    this.lastOmega = initialSpeeds.omega;
    this.lastCrossTrackErrorMeters = 0.0;
  }

  public ChassisVelocities calculate(
      Pose2d currentPose,
      MotionConstraints constraints,
      double dtSeconds,
      Supplier<OptionalDouble> rotationOverrideRadPerSec) {
    if (waypoints.size() < 2) {
      return new ChassisVelocities(0.0, 0.0, 0.0);
    }

    Translation2d pos = currentPose.getTranslation();
    advanceWaypointIfReached(pos);

    Translation2d segStart = waypoints.get(activeIndex - 1);
    Translation2d segEnd = waypoints.get(activeIndex);
    Translation2d toTarget = segEnd.minus(pos);
    double distToTarget = toTarget.getNorm();
    double remainingDist = computeRemainingDistance(pos);

    // Slow down early enough for the corners ahead and to stop at the end, so the robot does not
    // swing wide of the route.
    double brakingLimit =
        PathSpeedLimits.speedLimit(
            waypoints,
            activeIndex,
            pos,
            constraints.maxLinearMps(),
            constraints.maxLinearAccelMps2(),
            handoffRadiusMeters);
    double desiredSpeed =
        Math.min(Math.min(constraints.maxLinearMps(), remainingDist * translationKp), brakingLimit);
    double dirX = distToTarget > MIN_SEGMENT_METERS ? toTarget.getX() / distToTarget : 0.0;
    double dirY = distToTarget > MIN_SEGMENT_METERS ? toTarget.getY() / distToTarget : 0.0;

    Translation2d segVec = segEnd.minus(segStart);
    double segLen = segVec.getNorm();
    double cteCorrX = 0.0;
    double cteCorrY = 0.0;
    if (segLen > MIN_SEGMENT_METERS) {
      double ux = segVec.getX() / segLen;
      double uy = segVec.getY() / segLen;
      double relX = pos.getX() - segStart.getX();
      double relY = pos.getY() - segStart.getY();
      double signedCte = relX * (-uy) + relY * ux;
      lastCrossTrackErrorMeters = Math.abs(signedCte);
      double corrMag =
          Math.clamp(
              -signedCte * crossTrackKp, -constraints.maxLinearMps(), constraints.maxLinearMps());
      cteCorrX = corrMag * (-uy);
      cteCorrY = corrMag * ux;
    }

    double reqVx = dirX * desiredSpeed + cteCorrX;
    double reqVy = dirY * desiredSpeed + cteCorrY;
    double reqSpeed = Math.hypot(reqVx, reqVy);
    if (reqSpeed > constraints.maxLinearMps()) {
      double scale = constraints.maxLinearMps() / reqSpeed;
      reqVx *= scale;
      reqVy *= scale;
    }

    double maxDeltaV = constraints.maxLinearAccelMps2() * Math.max(1e-3, dtSeconds);
    double dvx = reqVx - lastVx;
    double dvy = reqVy - lastVy;
    double dv = Math.hypot(dvx, dvy);
    if (dv > maxDeltaV) {
      double scale = maxDeltaV / dv;
      reqVx = lastVx + dvx * scale;
      reqVy = lastVy + dvy * scale;
    }

    double reqOmega;
    OptionalDouble override =
        rotationOverrideRadPerSec != null
            ? rotationOverrideRadPerSec.get()
            : OptionalDouble.empty();
    if (override.isPresent() && Double.isFinite(override.getAsDouble())) {
      reqOmega =
          Math.clamp(
              override.getAsDouble(),
              -constraints.maxAngularRadPerSec(),
              constraints.maxAngularRadPerSec());
    } else {
      double headingErr = goalHeading.minus(currentPose.getRotation()).getRadians();
      reqOmega =
          Math.clamp(
              headingErr * headingKp,
              -constraints.maxAngularRadPerSec(),
              constraints.maxAngularRadPerSec());
    }
    double maxDeltaOmega = constraints.maxAngularAccelRadPerSec2() * Math.max(1e-3, dtSeconds);
    reqOmega = lastOmega + Math.clamp(reqOmega - lastOmega, -maxDeltaOmega, maxDeltaOmega);

    lastVx = reqVx;
    lastVy = reqVy;
    lastOmega = reqOmega;
    return new ChassisVelocities(reqVx, reqVy, reqOmega);
  }

  public double getRemainingDistanceMeters(Translation2d currentPos) {
    return computeRemainingDistance(currentPos);
  }

  public double getLastCrossTrackErrorMeters() {
    return lastCrossTrackErrorMeters;
  }

  public ChassisVelocities getLastCommandedVelocities() {
    return new ChassisVelocities(lastVx, lastVy, lastOmega);
  }

  public List<Translation2d> getWaypoints() {
    return waypoints;
  }

  private void advanceWaypointIfReached(Translation2d pos) {
    while (activeIndex < waypoints.size() - 1) {
      Translation2d a = waypoints.get(activeIndex - 1);
      Translation2d b = waypoints.get(activeIndex);
      if (pos.getDistance(b) <= handoffRadiusMeters) {
        activeIndex++;
        continue;
      }
      Translation2d ab = b.minus(a);
      double len = ab.getNorm();
      if (len > MIN_SEGMENT_METERS) {
        double proj =
            ((pos.getX() - a.getX()) * ab.getX() + (pos.getY() - a.getY()) * ab.getY())
                / (len * len);
        double threshold = Math.clamp(1.0 - (handoffRadiusMeters / len), 0.0, 1.0);
        if (proj >= threshold) {
          activeIndex++;
          continue;
        }
      }
      break;
    }
  }

  private double computeRemainingDistance(Translation2d pos) {
    if (waypoints.size() < 2) {
      return 0.0;
    }
    double dist = pos.getDistance(waypoints.get(activeIndex));
    for (int i = activeIndex; i < waypoints.size() - 1; i++) {
      dist += waypoints.get(i).getDistance(waypoints.get(i + 1));
    }
    return dist;
  }
}
