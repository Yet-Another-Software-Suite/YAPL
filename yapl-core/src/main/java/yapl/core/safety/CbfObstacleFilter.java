// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.safety;

import java.util.List;
import java.util.Objects;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Zero-solver Control Barrier Function (CBF) safety filter (Singletary &amp; Ames) using bounded
 * alternating half-space projection with fail-closed stop on infeasible multi-obstacle pinches.
 */
public final class CbfObstacleFilter {
  private static final double MIN_NORM = 1e-6;
  private static final int MAX_PROJECTION_PASSES = 8;
  private static final double VIOLATION_EPSILON = 1e-4;

  public record CircularObstacle(Translation2d center, double clearanceRadiusMeters) {
    public CircularObstacle {
      Objects.requireNonNull(center, "center must not be null");
      if (!Double.isFinite(clearanceRadiusMeters) || clearanceRadiusMeters <= 0.0) {
        throw new IllegalArgumentException("clearanceRadiusMeters must be positive");
      }
    }
  }

  private final double alpha;

  public CbfObstacleFilter(double alpha) {
    if (!Double.isFinite(alpha) || alpha <= 0.0) {
      throw new IllegalArgumentException("alpha must be positive");
    }
    this.alpha = alpha;
  }

  public static CbfObstacleFilter defaultFilter() {
    return new CbfObstacleFilter(1.0);
  }

  public ChassisVelocities filter(
      Translation2d robotPos,
      ChassisVelocities desired,
      List<CircularObstacle> obstacles,
      double maxLinearMps) {
    if (robotPos == null
        || desired == null
        || !Double.isFinite(robotPos.getX())
        || !Double.isFinite(robotPos.getY())
        || !Double.isFinite(desired.vx)
        || !Double.isFinite(desired.vy)
        || !Double.isFinite(desired.omega)
        || !Double.isFinite(maxLinearMps)
        || maxLinearMps <= 0.0) {
      return new ChassisVelocities(0.0, 0.0, 0.0);
    }
    if (obstacles == null || obstacles.isEmpty()) {
      return desired;
    }

    double vx = desired.vx;
    double vy = desired.vy;
    boolean modified = false;

    for (int pass = 0; pass < MAX_PROJECTION_PASSES; pass++) {
      boolean violatedThisPass = false;
      for (int i = 0; i < obstacles.size(); i++) {
        CircularObstacle obs = obstacles.get(i);
        double dx = robotPos.getX() - obs.center().getX();
        double dy = robotPos.getY() - obs.center().getY();
        double dist = Math.hypot(dx, dy);
        if (dist < MIN_NORM) {
          return new ChassisVelocities(0.0, 0.0, desired.omega);
        }
        double nx = dx / dist;
        double ny = dy / dist;
        double h = dist - obs.clearanceRadiusMeters();
        double hDot = nx * vx + ny * vy;
        double psi = hDot + alpha * h;
        if (psi < 0.0) {
          vx -= psi * nx;
          vy -= psi * ny;
          violatedThisPass = true;
          modified = true;
        }
      }
      if (!violatedThisPass) {
        break;
      }
    }

    double speed = Math.hypot(vx, vy);
    if (speed > maxLinearMps && speed > MIN_NORM) {
      double scale = maxLinearMps / speed;
      vx *= scale;
      vy *= scale;
      modified = true;
    }

    // Fail closed if multi-obstacle pinch or speed-clamped escape remains infeasible.
    for (int i = 0; i < obstacles.size(); i++) {
      CircularObstacle obs = obstacles.get(i);
      double dx = robotPos.getX() - obs.center().getX();
      double dy = robotPos.getY() - obs.center().getY();
      double dist = Math.hypot(dx, dy);
      if (dist < MIN_NORM) {
        return new ChassisVelocities(0.0, 0.0, desired.omega);
      }
      double nx = dx / dist;
      double ny = dy / dist;
      double h = dist - obs.clearanceRadiusMeters();
      double psi = (nx * vx + ny * vy) + alpha * h;
      if (psi < -VIOLATION_EPSILON) {
        return new ChassisVelocities(0.0, 0.0, desired.omega);
      }
    }
    return modified ? new ChassisVelocities(vx, vy, desired.omega) : desired;
  }
}
