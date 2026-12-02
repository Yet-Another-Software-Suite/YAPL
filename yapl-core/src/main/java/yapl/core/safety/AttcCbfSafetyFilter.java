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
 * half-spaces using bounded alternating projection. In strict mode ({@code pushThroughSlackMps ==
 * 0.0}), fails closed to zero velocity on infeasible multi-obstacle pinches; in soft-yield mode
 * ({@link #withSoftYield(double, double)}), applies bounded tangential sliding so FRC robots curve
 * smoothly around defenders instead of stalling at 0 m/s.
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

  public static final double DEFAULT_SOFT_ALPHA_GAIN = 1.10;
  public static final double DEFAULT_SOFT_HORIZON_SEC = 0.20;
  public static final double DEFAULT_PUSH_THROUGH_SLACK_MPS = 0.65;
  public static final double DEFAULT_TANGENTIAL_SLIDE_WEIGHT = 0.45;

  private static final int MAX_PROJECTION_PASSES = 32;
  private static final double MIN_NORM_SQ = 1e-9;
  private static final double VIOLATION_EPS = 1e-4;

  private final double alphaGain;
  private final double horizonSec;
  private final double maxSpeedMps;
  private final double pushThroughSlackMps;
  private final double tangentialSlideWeight;

  /**
   * Creates a strict fail-closed aTTC-CBF filter with reachability tube lookahead.
   *
   * @param alphaGain CBF class-K decay gain in {@code (0, 10]} (typically 0.5 to 2.0)
   * @param horizonSec reachability lookahead horizon in seconds in {@code [0, 1.0]}
   * @param maxSpeedMps maximum allowable filtered translational speed in m/s (&gt; 0)
   */
  public AttcCbfSafetyFilter(double alphaGain, double horizonSec, double maxSpeedMps) {
    this(alphaGain, horizonSec, maxSpeedMps, 0.0, 0.0);
  }

  private AttcCbfSafetyFilter(
      double alphaGain,
      double horizonSec,
      double maxSpeedMps,
      double pushThroughSlackMps,
      double tangentialSlideWeight) {
    if (!Double.isFinite(alphaGain) || alphaGain <= 0.0) {
      throw new IllegalArgumentException("alphaGain must be finite and > 0");
    }
    if (!Double.isFinite(horizonSec) || horizonSec < 0.0 || horizonSec > 1.0) {
      throw new IllegalArgumentException("horizonSec must be in [0, 1.0]");
    }
    if (!Double.isFinite(maxSpeedMps) || maxSpeedMps <= 0.0) {
      throw new IllegalArgumentException("maxSpeedMps must be finite and > 0");
    }
    if (!Double.isFinite(pushThroughSlackMps) || pushThroughSlackMps < 0.0) {
      throw new IllegalArgumentException("pushThroughSlackMps must be finite and >= 0");
    }
    if (!Double.isFinite(tangentialSlideWeight)
        || tangentialSlideWeight < 0.0
        || tangentialSlideWeight > 1.0) {
      throw new IllegalArgumentException("tangentialSlideWeight must be in [0, 1.0]");
    }
    this.alphaGain = alphaGain;
    this.horizonSec = horizonSec;
    this.maxSpeedMps = maxSpeedMps;
    this.pushThroughSlackMps = pushThroughSlackMps;
    this.tangentialSlideWeight = tangentialSlideWeight;
  }

  /**
   * Creates an aTTC-CBF filter pre-configured with field-tested FRC soft-yield and tangential
   * slide defaults so robots steer smoothly around defenders instead of stalling at 0 m/s.
   */
  public static AttcCbfSafetyFilter softYieldDefaults(double maxSpeedMps) {
    return new AttcCbfSafetyFilter(
        DEFAULT_SOFT_ALPHA_GAIN,
        DEFAULT_SOFT_HORIZON_SEC,
        maxSpeedMps,
        DEFAULT_PUSH_THROUGH_SLACK_MPS,
        DEFAULT_TANGENTIAL_SLIDE_WEIGHT);
  }

  /**
   * Returns a new filter copy with soft-yield push-through slack and tangential sliding enabled.
   *
   * @param pushThroughSlackMps allowable barrier slack in m/s (>= 0; 0 restores strict fail-closed)
   * @param tangentialSlideWeight tangential redirection fraction in [0, 1.0] when blocked head-on
   */
  public AttcCbfSafetyFilter withSoftYield(
      double pushThroughSlackMps, double tangentialSlideWeight) {
    return new AttcCbfSafetyFilter(
        alphaGain, horizonSec, maxSpeedMps, pushThroughSlackMps, tangentialSlideWeight);
  }

  public double getPushThroughSlackMps() {
    return pushThroughSlackMps;
  }

  public double getTangentialSlideWeight() {
    return tangentialSlideWeight;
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
   * closed to zero velocity on non-finite inputs or strict-mode infeasible multi-obstacle pinches;
   * in soft-yield mode, applies bounded tangential sliding to avoid defender deadlocks.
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
    double desiredSpeed = Math.hypot(desired.vx, desired.vy);

    double closestDist = Double.POSITIVE_INFINITY;
    double closestNx = 1.0;
    double closestNy = 0.0;
    boolean hitBarrier = false;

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
        if (pass == 0 && dist < closestDist) {
          closestDist = dist;
          closestNx = nx;
          closestNy = ny;
        }
        double relVx = ux - obs.vxMps();
        double relVy = uy - obs.vyMps();
        double psi = nx * relVx + ny * relVy + alphaGain * h + pushThroughSlackMps;
        if (psi < 0.0) {
          ux -= psi * nx;
          uy -= psi * ny;
          adjusted = true;
          hitBarrier = true;
        }
      }
      if (!adjusted) {
        break;
      }
    }

    // In soft-yield mode, add tangential slide when a head-on defender slows the robot down
    if (hitBarrier && tangentialSlideWeight > 0.0 && desiredSpeed > 0.25) {
      double projectedSpeed = Math.hypot(ux, uy);
      if (projectedSpeed < 0.5 * desiredSpeed) {
        double tx = -closestNy;
        double ty = closestNx;
        double dot = tx * desired.vx + ty * desired.vy;
        double sign = dot >= 0.0 ? 1.0 : -1.0;
        double slideSpeed = Math.min(maxSpeedMps, desiredSpeed * tangentialSlideWeight);
        ux += sign * tx * slideSpeed;
        uy += sign * ty * slideSpeed;
      }
    }

    ChassisVelocities clamped = clampSpeed(ux, uy, desired.omega);
    double allowedViolation = VIOLATION_EPS + pushThroughSlackMps;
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
      if (psi < -allowedViolation) {
        if (pushThroughSlackMps > 0.0 && tangentialSlideWeight > 0.0 && desiredSpeed > 0.1) {
          // Soft-yield tangential escape instead of hard 0 m/s deadlock
          double tx = -closestNy;
          double ty = closestNx;
          double sign = (tx * desired.vx + ty * desired.vy) >= 0.0 ? 1.0 : -1.0;
          double slide = Math.min(maxSpeedMps, desiredSpeed * tangentialSlideWeight);
          return clampSpeed(sign * tx * slide, sign * ty * slide, desired.omega);
        }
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
