// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.safety;

import java.util.List;
import java.util.Objects;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Adversarial Time-to-Collision Control Barrier Function (aTTC-CBF) safety filter with
 * velocity-bounded stochastic reachability tube inflation for aggressive defenders.
 *
 * <p>Inflates each adversarial obstacle by its worst-case reachability envelope over a short
 * lookahead horizon {@code horizonSec} and projects desired chassis velocities onto the safe
 * half-spaces using bounded alternating projection, failing closed to zero velocity on infeasible
 * multi-obstacle pinches or non-finite inputs.
 */
public final class AttcCbfSafetyFilter {

  /** Immutable dynamic adversarial obstacle state. */
  public record AdversarialObstacle(
      Translation2d position,
      double vxMps,
      double vyMps,
      double baseRadiusMeters,
      double maxAdversarialAccelMps2,
      double uncertaintyMarginMeters) {

    public AdversarialObstacle {
      Objects.requireNonNull(position, "position must not be null");
      if (!Double.isFinite(position.getX())
          || !Double.isFinite(position.getY())
          || !Double.isFinite(vxMps)
          || !Double.isFinite(vyMps)
          || !Double.isFinite(baseRadiusMeters)
          || baseRadiusMeters <= 0.0
          || !Double.isFinite(maxAdversarialAccelMps2)
          || maxAdversarialAccelMps2 < 0.0
          || !Double.isFinite(uncertaintyMarginMeters)
          || uncertaintyMarginMeters < 0.0) {
        throw new IllegalArgumentException("Invalid AdversarialObstacle parameters");
      }
    }
  }

  private static final int MAX_PROJECTION_PASSES = 32;
  private static final double MIN_NORM_SQ = 1e-9;
  private static final double VIOLATION_EPS = 1e-4;

  private final double alphaGain;
  private final double horizonSec;
  private final double maxSpeedMps;

  /**
   * Creates an aTTC-CBF filter with reachability tube lookahead.
   *
   * @param alphaGain CBF class-K decay gain in {@code (0, 10]} (typically 0.5 to 2.0)
   * @param horizonSec reachability lookahead horizon in seconds in {@code [0, 1.0]}
   * @param maxSpeedMps maximum allowable filtered translational speed in m/s (&gt; 0)
   */
  public AttcCbfSafetyFilter(double alphaGain, double horizonSec, double maxSpeedMps) {
    if (!Double.isFinite(alphaGain) || alphaGain <= 0.0) {
      throw new IllegalArgumentException("alphaGain must be finite and > 0");
    }
    if (!Double.isFinite(horizonSec) || horizonSec < 0.0 || horizonSec > 1.0) {
      throw new IllegalArgumentException("horizonSec must be in [0, 1.0]");
    }
    if (!Double.isFinite(maxSpeedMps) || maxSpeedMps <= 0.0) {
      throw new IllegalArgumentException("maxSpeedMps must be finite and > 0");
    }
    this.alphaGain = alphaGain;
    this.horizonSec = horizonSec;
    this.maxSpeedMps = maxSpeedMps;
  }

  /**
   * Computes the inflated reachability radius {@code R_eff = R_base + sigma + 0.5 * a_adv * T^2}
   * for an adversarial obstacle.
   *
   * @param obs adversarial obstacle
   * @return effective reachability tube radius in meters
   */
  public double effectiveTubeRadiusMeters(AdversarialObstacle obs) {
    Objects.requireNonNull(obs, "obs must not be null");
    return obs.baseRadiusMeters()
        + obs.uncertaintyMarginMeters()
        + 0.5 * obs.maxAdversarialAccelMps2() * horizonSec * horizonSec;
  }

  /**
   * Filters a desired field-relative velocity against all adversarial reachability tubes. Fails
   * closed to zero velocity on any non-finite input or infeasible multi-obstacle pinch.
   *
   * @param robotPos ego robot field position in meters
   * @param desired desired field-relative chassis velocities
   * @param obstacles list of adversarial obstacles
   * @return safe field-relative chassis velocities
   */
  public ChassisVelocities filter(
      Translation2d robotPos, ChassisVelocities desired, List<AdversarialObstacle> obstacles) {
    if (robotPos == null
        || desired == null
        || !Double.isFinite(robotPos.getX())
        || !Double.isFinite(robotPos.getY())
        || !Double.isFinite(desired.vx)
        || !Double.isFinite(desired.vy)
        || !Double.isFinite(desired.omega)) {
      return new ChassisVelocities(0.0, 0.0, 0.0);
    }
    if (obstacles == null || obstacles.isEmpty()) {
      return clampSpeed(desired.vx, desired.vy, desired.omega);
    }

    double ux = desired.vx;
    double uy = desired.vy;

    for (int pass = 0; pass < MAX_PROJECTION_PASSES; pass++) {
      boolean adjusted = false;
      for (int i = 0; i < obstacles.size(); i++) {
        AdversarialObstacle obs = obstacles.get(i);
        double predX = obs.position().getX() + obs.vxMps() * horizonSec;
        double predY = obs.position().getY() + obs.vyMps() * horizonSec;
        double dx = robotPos.getX() - predX;
        double dy = robotPos.getY() - predY;
        double distSq = dx * dx + dy * dy;
        if (distSq < MIN_NORM_SQ) {
          return new ChassisVelocities(0.0, 0.0, 0.0);
        }
        double dist = Math.sqrt(distSq);
        double rEff = effectiveTubeRadiusMeters(obs);
        double h = dist - rEff;
        double nx = dx / dist;
        double ny = dy / dist;
        double relVx = ux - obs.vxMps();
        double relVy = uy - obs.vyMps();
        double psi = nx * relVx + ny * relVy + alphaGain * h;
        if (psi < 0.0) {
          ux -= psi * nx;
          uy -= psi * ny;
          adjusted = true;
        }
      }
      if (!adjusted) {
        break;
      }
    }

    ChassisVelocities clamped = clampSpeed(ux, uy, desired.omega);
    for (int i = 0; i < obstacles.size(); i++) {
      AdversarialObstacle obs = obstacles.get(i);
      double predX = obs.position().getX() + obs.vxMps() * horizonSec;
      double predY = obs.position().getY() + obs.vyMps() * horizonSec;
      double dx = robotPos.getX() - predX;
      double dy = robotPos.getY() - predY;
      double dist = Math.hypot(dx, dy);
      if (dist < 1e-6) {
        return new ChassisVelocities(0.0, 0.0, 0.0);
      }
      double rEff = effectiveTubeRadiusMeters(obs);
      double h = dist - rEff;
      double nx = dx / dist;
      double ny = dy / dist;
      double psi =
          nx * (clamped.vx - obs.vxMps()) + ny * (clamped.vy - obs.vyMps()) + alphaGain * h;
      if (psi < -VIOLATION_EPS) {
        return new ChassisVelocities(0.0, 0.0, 0.0);
      }
    }
    return clamped;
  }

  private ChassisVelocities clampSpeed(double vx, double vy, double omega) {
    double speed = Math.hypot(vx, vy);
    if (speed > maxSpeedMps && speed > 1e-9) {
      double scale = maxSpeedMps / speed;
      return new ChassisVelocities(vx * scale, vy * scale, omega);
    }
    return new ChassisVelocities(vx, vy, omega);
  }
}
