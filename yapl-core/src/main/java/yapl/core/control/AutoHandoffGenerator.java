// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.control;

import java.util.ArrayList;
import java.util.List;
import org.wpilib.math.geometry.Translation2d;

/**
 * external polyline planners 2027-inspired joint automatic corner handoff-radius and velocity-cap generator.
 *
 * <p>Computes safe intermediate waypoint handoff radii (minimum {@code 0.05 m}) and lateral
 * acceleration-bounded corner speeds from segment geometry and chassis acceleration limits.
 */
public final class AutoHandoffGenerator {
  public static final double MIN_AUTO_RADIUS_METERS = 0.05;

  public record WaypointProfile(
      Translation2d position, double handoffRadiusMeters, double maxCornerSpeedMps) {}

  private AutoHandoffGenerator() {}

  /** Generates per-waypoint handoff radii and corner velocity caps along {@code waypoints}. */
  public static List<WaypointProfile> generate(
      List<Translation2d> waypoints,
      double maxLinearSpeedMps,
      double maxLateralAccelMps2,
      double safetyFactor) {
    if (waypoints == null || waypoints.isEmpty()) {
      return List.of();
    }
    double vMax = 4.0;
    if (Double.isFinite(maxLinearSpeedMps) && maxLinearSpeedMps > 0.0) {
      vMax = maxLinearSpeedMps;
    }
    double aLat = 6.0;
    if (Double.isFinite(maxLateralAccelMps2) && maxLateralAccelMps2 > 0.0) {
      aLat = maxLateralAccelMps2;
    }
    double sf = Double.isFinite(safetyFactor) ? Math.clamp(safetyFactor, 0.1, 1.0) : 1.0;

    List<WaypointProfile> out = new ArrayList<>(waypoints.size());
    int n = waypoints.size();
    for (int i = 0; i < n; i++) {
      Translation2d cur = waypoints.get(i);
      if (i == 0 || i == n - 1) {
        out.add(new WaypointProfile(cur, MIN_AUTO_RADIUS_METERS, vMax * sf));
        continue;
      }
      Translation2d prev = waypoints.get(i - 1);
      Translation2d next = waypoints.get(i + 1);
      double lenIn = prev.getDistance(cur);
      double lenOut = cur.getDistance(next);
      double minSeg = Math.min(lenIn, lenOut);

      double radius = Math.max(MIN_AUTO_RADIUS_METERS, Math.min(0.45 * minSeg, 0.75));
      double cornerSpeed = vMax * sf;
      if (lenIn > 1e-6 && lenOut > 1e-6) {
        double ux1 = (cur.getX() - prev.getX()) / lenIn;
        double uy1 = (cur.getY() - prev.getY()) / lenIn;
        double ux2 = (next.getX() - cur.getX()) / lenOut;
        double uy2 = (next.getY() - cur.getY()) / lenOut;
        double cosTurn = Math.clamp(ux1 * ux2 + uy1 * uy2, -1.0, 1.0);
        double turnAngle = Math.acos(cosTurn);
        if (turnAngle > 0.05) {
          // Circular arc curvature radius R_arc = radius / tan(turnAngle / 2)
          double arcRadius = radius / Math.max(1e-3, Math.tan(0.5 * turnAngle));
          cornerSpeed = Math.min(vMax * sf, Math.sqrt(aLat * sf * arcRadius));
        }
      }
      out.add(new WaypointProfile(cur, radius, cornerSpeed));
    }
    return List.copyOf(out);
  }
}
