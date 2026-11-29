// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.nav;

import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Objects;
import org.wpilib.math.geometry.Translation2d;

/**
 * Promotes confirmed disabled or disconnected robots into temporary inflated circular obstacles on
 * a {@link NavGrid} using Minkowski safety radius {@code r_dead + r_self + safetyMarginMeters}, and
 * demotes them cleanly if motion resumes.
 */
public final class DisabledRobotObstaclePromoter {

  /** Immutable promoted obstacle record for a disabled robot. */
  public record PromotedObstacle(
      String robotId, Translation2d position, double inflatedRadiusMeters) {}

  private final double selfRadiusMeters;
  private final double safetyMarginMeters;
  private final Map<String, PromotedObstacle> promoted = new LinkedHashMap<>();

  /**
   * Creates a promoter with Minkowski inflation parameters.
   *
   * @param selfRadiusMeters ego robot circumradius in meters (&gt; 0)
   * @param safetyMarginMeters extra safety clearance margin in meters (&gt;= 0)
   */
  public DisabledRobotObstaclePromoter(double selfRadiusMeters, double safetyMarginMeters) {
    if (!Double.isFinite(selfRadiusMeters) || selfRadiusMeters <= 0.0) {
      throw new IllegalArgumentException("selfRadiusMeters must be finite and > 0");
    }
    if (!Double.isFinite(safetyMarginMeters) || safetyMarginMeters < 0.0) {
      throw new IllegalArgumentException("safetyMarginMeters must be finite and >= 0");
    }
    this.selfRadiusMeters = selfRadiusMeters;
    this.safetyMarginMeters = safetyMarginMeters;
  }

  /**
   * Promotes or updates a disabled robot at its last verified field pose.
   *
   * @param robotId unique tracked robot identifier
   * @param lastVerifiedPose last finite field position in meters
   * @param deadRobotRadiusMeters disabled robot circumradius in meters (&gt; 0)
   * @return promoted obstacle record
   */
  public PromotedObstacle promote(
      String robotId, Translation2d lastVerifiedPose, double deadRobotRadiusMeters) {
    Objects.requireNonNull(robotId, "robotId must not be null");
    Objects.requireNonNull(lastVerifiedPose, "lastVerifiedPose must not be null");
    if (robotId.isBlank()) {
      throw new IllegalArgumentException("robotId must not be blank");
    }
    if (!Double.isFinite(lastVerifiedPose.getX()) || !Double.isFinite(lastVerifiedPose.getY())) {
      throw new IllegalArgumentException("lastVerifiedPose coordinates must be finite");
    }
    if (!Double.isFinite(deadRobotRadiusMeters) || deadRobotRadiusMeters <= 0.0) {
      throw new IllegalArgumentException("deadRobotRadiusMeters must be finite and > 0");
    }
    double inflated = deadRobotRadiusMeters + selfRadiusMeters + safetyMarginMeters;
    PromotedObstacle obstacle = new PromotedObstacle(robotId, lastVerifiedPose, inflated);
    promoted.put(robotId, obstacle);
    return obstacle;
  }

  /**
   * Demotes a previously disabled robot when motion resumes.
   *
   * @param robotId tracked robot identifier
   * @return true if the robot was promoted and has now been removed
   */
  public boolean demote(String robotId) {
    Objects.requireNonNull(robotId, "robotId must not be null");
    return promoted.remove(robotId) != null;
  }

  /** Clears all promoted disabled-robot obstacles. */
  public void clear() {
    promoted.clear();
  }

  /**
   * Stamps all currently promoted disabled-robot obstacles into the supplied {@link NavGrid}'s
   * dynamic obstacle layer without modifying permanent field structures.
   *
   * @param navGrid target navigation grid
   */
  public void stampIntoNavGrid(NavGrid navGrid) {
    Objects.requireNonNull(navGrid, "navGrid must not be null");
    for (PromotedObstacle obs : promoted.values()) {
      navGrid.addDynamicCircle(obs.position(), obs.inflatedRadiusMeters());
    }
  }

  /**
   * Returns an unmodifiable view of currently promoted disabled robots.
   *
   * @return map of robotId to promoted obstacle
   */
  public Map<String, PromotedObstacle> promotedObstacles() {
    return Collections.unmodifiableMap(promoted);
  }
}
