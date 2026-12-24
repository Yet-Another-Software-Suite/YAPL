// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.control;

import java.util.List;
import org.wpilib.math.geometry.Translation2d;

/**
 * Speed limits that let a robot brake in time: for the corners of a polyline and for the end of
 * the path.
 *
 * <p>A robot that reaches a corner at full speed has to cancel the part of its velocity that points
 * away from the next segment. With a limited acceleration that takes distance, so the robot swings
 * wide of the corner. {@link #cornerSpeed} caps the speed at a corner so the turn fits inside
 * {@link #CORNER_TOLERANCE_METERS}, and {@link #speedLimit} brakes for that cap (and for the end of
 * the path) early enough, counting on {@link #BRAKING_ACCEL_FRACTION} of the acceleration limit.
 */
public final class PathSpeedLimits {
  /** How far the robot may drift past a corner while it turns onto the next segment, in meters. */
  public static final double CORNER_TOLERANCE_METERS = 0.15;

  /**
   * Share of the acceleration limit that braking plans count on. A drivetrain reaches a new
   * velocity a little after it is commanded, so a plan that brakes at the full limit starts too
   * late and overshoots; the rest is headroom for that lag.
   */
  public static final double BRAKING_ACCEL_FRACTION = 0.7;

  private static final double MIN_SEGMENT_METERS = 1e-6;

  /** Points closer together than this, in meters, count as one point. */
  private static final double SAME_POINT_METERS = 0.01;

  /**
   * How far to each side of a point to look, in meters, when points are close together. A corner
   * drawn as many small bends turns little at each one, and rounded coordinates make neighbors look
   * bent when the path is not.
   */
  private static final double CURVE_SPAN_METERS = 0.1;

  private PathSpeedLimits() {}

  /**
   * The highest speed from which a robot can still slow to {@code endSpeedMps} within {@code
   * distanceMeters}.
   *
   * @param endSpeedMps speed allowed at the end of the distance, in m/s
   * @param distanceMeters distance left, in meters
   * @param accelMps2 braking acceleration, in m/s^2
   * @return the speed limit, in m/s
   */
  public static double brakingSpeed(double endSpeedMps, double distanceMeters, double accelMps2) {
    return Math.sqrt(
        endSpeedMps * endSpeedMps + 2.0 * Math.max(0.0, accelMps2) * Math.max(0.0, distanceMeters));
  }

  /**
   * The highest speed at which the robot can turn from segment {@code a -> corner} onto {@code
   * corner -> b} without drifting more than {@link #CORNER_TOLERANCE_METERS} past the corner.
   *
   * @param a start of the incoming segment
   * @param corner the corner
   * @param b end of the outgoing segment
   * @param maxSpeedMps the robot's top speed, in m/s
   * @param accelMps2 the robot's acceleration limit, in m/s^2
   * @return the corner speed limit, in m/s (between 0 and {@code maxSpeedMps})
   */
  public static double cornerSpeed(
      Translation2d a,
      Translation2d corner,
      Translation2d b,
      double maxSpeedMps,
      double accelMps2) {
    Translation2d in = corner.minus(a);
    Translation2d out = b.minus(corner);
    double inLen = in.getNorm();
    double outLen = out.getNorm();
    if (inLen < MIN_SEGMENT_METERS || outLen < MIN_SEGMENT_METERS) {
      return maxSpeedMps;
    }
    double cos = (in.getX() * out.getX() + in.getY() * out.getY()) / (inLen * outLen);
    double turn = Math.acos(Math.clamp(cos, -1.0, 1.0));
    // Turning by `turn` changes the velocity by v * 2 sin(turn / 2). Doing that within the
    // tolerance at the acceleration limit allows v = sqrt(2 a d) / (2 sin(turn / 2)).
    double deltaPerSpeed = 2.0 * Math.sin(turn / 2.0);
    if (deltaPerSpeed < 1e-6) {
      return maxSpeedMps;
    }
    double v = Math.sqrt(2.0 * Math.max(0.0, accelMps2) * CORNER_TOLERANCE_METERS) / deltaPerSpeed;
    return Math.min(maxSpeedMps, v);
  }

  /**
   * The highest speed at which the robot can pass {@code points.get(index)}. Unlike {@link
   * #cornerSpeed}, it looks past repeated points, and it also limits curves drawn as many small
   * bends, so the turn takes no more than {@code accelMps2} of sideways acceleration.
   *
   * @param points the polyline
   * @param index index of the point; the first and last points are not corners
   * @param maxSpeedMps the robot's top speed, in m/s
   * @param accelMps2 the robot's acceleration limit, in m/s^2
   * @return the speed limit, in m/s (between 0 and {@code maxSpeedMps})
   */
  public static double cornerSpeedAt(
      List<Translation2d> points, int index, double maxSpeedMps, double accelMps2) {
    Translation2d corner = points.get(index);
    int before = neighbor(points, index, -1, SAME_POINT_METERS);
    int after = neighbor(points, index, 1, SAME_POINT_METERS);
    if (before < 0 || after < 0) {
      return maxSpeedMps;
    }
    double limit =
        cornerSpeed(points.get(before), corner, points.get(after), maxSpeedMps, accelMps2);

    int farBefore = neighbor(points, index, -1, CURVE_SPAN_METERS);
    int farAfter = neighbor(points, index, 1, CURVE_SPAN_METERS);
    if (farBefore < 0 || farAfter < 0) {
      return limit;
    }
    Translation2d a = points.get(farBefore);
    Translation2d b = points.get(farAfter);
    if (farBefore != before || farAfter != after) {
      limit = Math.min(limit, cornerSpeed(a, corner, b, maxSpeedMps, accelMps2));
    }
    return Math.min(limit, curveSpeed(a, corner, b, accelMps2));
  }

  /** The nearest point in direction {@code step} at least {@code distance} away, or -1. */
  private static int neighbor(List<Translation2d> points, int index, int step, double distance) {
    Translation2d from = points.get(index);
    for (int i = index + step; i >= 0 && i < points.size(); i += step) {
      if (from.getDistance(points.get(i)) >= distance) {
        return i;
      }
    }
    return -1;
  }

  /** The speed that needs {@code accelMps2} sideways on the circle through the three points. */
  private static double curveSpeed(
      Translation2d a, Translation2d corner, Translation2d b, double accelMps2) {
    double inX = corner.getX() - a.getX();
    double inY = corner.getY() - a.getY();
    double outX = b.getX() - corner.getX();
    double outY = b.getY() - corner.getY();
    double cross = Math.abs(inX * outY - inY * outX);
    if (cross < 1e-9) {
      return Double.POSITIVE_INFINITY;
    }
    double radius =
        Math.hypot(inX, inY) * Math.hypot(outX, outY) * a.getDistance(b) / (2.0 * cross);
    // At this radius the speed is the same as for turning straight back (cornerSpeed at 180
    // degrees). That fits inside the tolerance, so nothing needs to be slower.
    radius = Math.max(radius, CORNER_TOLERANCE_METERS / 2.0);
    return Math.sqrt(Math.max(0.0, accelMps2) * radius);
  }

  /**
   * The speed limit at {@code position}, heading for {@code points.get(nextIndex)}: low enough to
   * brake for every corner still ahead and to stop at the last point.
   *
   * @param points the polyline
   * @param nextIndex index of the point the robot is driving toward (at least 1)
   * @param position where the robot is
   * @param maxSpeedMps the robot's top speed, in m/s
   * @param accelMps2 the robot's acceleration limit, in m/s^2
   * @param cornerLeadMeters how far before each corner the robot must already be at the corner
   *     speed, in meters (a follower that turns onto the next segment early passes its handoff
   *     radius here)
   * @return the speed limit, in m/s
   */
  public static double speedLimit(
      List<Translation2d> points,
      int nextIndex,
      Translation2d position,
      double maxSpeedMps,
      double accelMps2,
      double cornerLeadMeters) {
    double limit = maxSpeedMps;
    double distance = position.getDistance(points.get(nextIndex));
    for (int i = nextIndex; i < points.size(); i++) {
      double endSpeed =
          i == points.size() - 1 ? 0.0 : cornerSpeedAt(points, i, maxSpeedMps, accelMps2);
      double brakeDistance =
          i == points.size() - 1 ? distance : Math.max(0.0, distance - cornerLeadMeters);
      limit =
          Math.min(
              limit, brakingSpeed(endSpeed, brakeDistance, accelMps2 * BRAKING_ACCEL_FRACTION));
      if (i < points.size() - 1) {
        distance += points.get(i).getDistance(points.get(i + 1));
      }
    }
    return limit;
  }
}
