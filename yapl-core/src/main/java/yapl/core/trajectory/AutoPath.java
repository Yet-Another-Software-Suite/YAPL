// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.AllianceFlipper;
import yapl.core.events.PathEvent;

/**
 * Immutable standalone YAPL path containing Blue-alliance waypoints, time-parameterized trajectory
 * samples, and scheduled {@link PathEvent} triggers.
 *
 * <p>Waypoints, samples, and event poses are in the coordinate system of the path's {@link
 * AllianceFlipper}, which is {@link yapl.core.FieldCoordinateSystem#CENTER_RED} by default.
 *
 * <p>{@code AutoPath} implements {@link TrajectorySource} directly so teams can pass any native
 * YAPL Studio path or generically imported path straight into {@code MotionController} or
 * {@code PathingCommands.followTrajectory(...)}.
 */
public final class AutoPath implements TrajectorySource {
  // Welded field from WPILib's 2026-rebuilt-welded.json. Keep in sync with studio/index.html.
  static final double DEFAULT_FIELD_LENGTH_METERS = 16.541;
  static final double DEFAULT_FIELD_WIDTH_METERS = 8.069;
  private static final double MIN_SEGMENT_METERS = 1e-6;
  private static final double MIN_DT_SECONDS = 1e-6;

  private final String name;
  private final List<Pose2d> waypoints;
  private final List<TrajectorySample> samples;
  private final List<PathEvent> events;
  private final double cruiseSpeedMps;
  private final AllianceFlipper allianceFlipper;

  /**
   * Creates a standalone {@link AutoPath}.
   *
   * @param name human-readable path name
   * @param waypoints ordered Blue-alliance waypoints (at least 2)
   * @param samples ordered time-stamped Blue-alliance samples (if empty, synthesized from waypoints)
   * @param events scheduled path events attached to this path
   * @param cruiseSpeedMps nominal cruise speed in m/s used when synthesizing samples
   * @param allianceFlipper flipper used when {@code flipForRed} is true, or {@code null} for the
   *     2026 welded field (16.541 m by 8.069 m) with {@code ROTATIONAL_180} symmetry and {@code
   *     CENTER_RED} poses
   */
  public AutoPath(
      String name,
      List<Pose2d> waypoints,
      List<TrajectorySample> samples,
      List<PathEvent> events,
      double cruiseSpeedMps,
      AllianceFlipper allianceFlipper) {
    this.name = Objects.requireNonNull(name, "name must not be null");
    Objects.requireNonNull(waypoints, "waypoints must not be null");
    Objects.requireNonNull(samples, "samples must not be null");
    Objects.requireNonNull(events, "events must not be null");
    if (!Double.isFinite(cruiseSpeedMps) || cruiseSpeedMps <= 0.0) {
      throw new IllegalArgumentException(
          "cruiseSpeedMps must be positive and finite, got " + cruiseSpeedMps);
    }
    this.cruiseSpeedMps = cruiseSpeedMps;
    this.allianceFlipper =
        allianceFlipper != null
            ? allianceFlipper
            : new AllianceFlipper(
                DEFAULT_FIELD_LENGTH_METERS,
                DEFAULT_FIELD_WIDTH_METERS,
                AllianceFlipper.FlipMode.ROTATIONAL_180);
    this.events = List.copyOf(events);

    if (!samples.isEmpty()) {
      this.samples = List.copyOf(samples);
      this.waypoints =
          waypoints.size() >= 2 ? List.copyOf(waypoints) : extractBoundaryWaypoints(this.samples);
    } else {
      if (waypoints.size() < 2) {
        throw new IllegalArgumentException(
            "AutoPath requires at least 2 waypoints when samples are empty");
      }
      this.waypoints = List.copyOf(waypoints);
      this.samples = synthesizeSamples(this.waypoints, cruiseSpeedMps);
    }
  }

  /** Returns the human-readable path name. */
  public String name() {
    return name;
  }

  /** Returns the immutable Blue-alliance waypoints. */
  public List<Pose2d> waypoints() {
    return waypoints;
  }

  /** Returns the immutable Blue-alliance trajectory samples. */
  public List<TrajectorySample> samples() {
    return samples;
  }

  /** Returns the immutable list of scheduled {@link PathEvent} triggers. */
  public List<PathEvent> events() {
    return events;
  }

  /** Returns the nominal cruise speed in m/s. */
  public double cruiseSpeedMps() {
    return cruiseSpeedMps;
  }

  /**
   * Returns a copy of this path configured with a custom {@link AllianceFlipper}. The poses are not
   * converted, so the flipper must use the coordinate system they are already in.
   */
  public AutoPath withAllianceFlipper(AllianceFlipper flipper) {
    Objects.requireNonNull(flipper, "flipper must not be null");
    return new AutoPath(name, waypoints, samples, events, cruiseSpeedMps, flipper);
  }

  /** Returns a copy of this path with additional or replaced {@link PathEvent} triggers. */
  public AutoPath withEvents(List<PathEvent> updatedEvents) {
    Objects.requireNonNull(updatedEvents, "updatedEvents must not be null");
    return new AutoPath(name, waypoints, samples, updatedEvents, cruiseSpeedMps, allianceFlipper);
  }

  @Override
  public double totalTimeSeconds() {
    return samples.isEmpty() ? 0.0 : samples.get(samples.size() - 1).timestampSeconds();
  }

  @Override
  public Optional<TrajectorySample> sampleAt(double timestampSeconds, boolean flipForRed) {
    if (samples.isEmpty() || !Double.isFinite(timestampSeconds)) {
      return Optional.empty();
    }
    TrajectorySample blue = interpolateBlue(timestampSeconds);
    return Optional.of(flipForRed ? flipSample(blue, allianceFlipper) : blue);
  }

  private TrajectorySample interpolateBlue(double t) {
    if (t <= samples.get(0).timestampSeconds() || samples.size() == 1) {
      return samples.get(0);
    }
    TrajectorySample last = samples.get(samples.size() - 1);
    if (t >= last.timestampSeconds()) {
      return last;
    }
    int lo = 0;
    int hi = samples.size() - 1;
    while (lo + 1 < hi) {
      int mid = (lo + hi) >>> 1;
      if (samples.get(mid).timestampSeconds() <= t) {
        lo = mid;
      } else {
        hi = mid;
      }
    }
    TrajectorySample a = samples.get(lo);
    TrajectorySample b = samples.get(hi);
    double dt = b.timestampSeconds() - a.timestampSeconds();
    if (dt <= MIN_DT_SECONDS) {
      return a;
    }
    double alpha = Math.max(0.0, Math.min(1.0, (t - a.timestampSeconds()) / dt));
    double x = lerp(a.pose().getX(), b.pose().getX(), alpha);
    double y = lerp(a.pose().getY(), b.pose().getY(), alpha);
    double heading =
        lerpAngle(a.pose().getRotation().getRadians(), b.pose().getRotation().getRadians(), alpha);
    double vx = lerp(a.fieldVelocities().vx, b.fieldVelocities().vx, alpha);
    double vy = lerp(a.fieldVelocities().vy, b.fieldVelocities().vy, alpha);
    double omega = lerp(a.fieldVelocities().omega, b.fieldVelocities().omega, alpha);
    return new TrajectorySample(
        t, new Pose2d(x, y, new Rotation2d(heading)), new ChassisVelocities(vx, vy, omega));
  }

  static TrajectorySample flipSample(TrajectorySample blue, AllianceFlipper flipper) {
    Pose2d flippedPose = flipper.flip(blue.pose());
    ChassisVelocities v = blue.fieldVelocities();
    ChassisVelocities flippedVel =
        flipper.getMode() == AllianceFlipper.FlipMode.ROTATIONAL_180
            ? new ChassisVelocities(-v.vx, -v.vy, v.omega)
            : new ChassisVelocities(-v.vx, v.vy, -v.omega);
    return new TrajectorySample(blue.timestampSeconds(), flippedPose, flippedVel);
  }

  private static List<Pose2d> extractBoundaryWaypoints(List<TrajectorySample> samples) {
    if (samples.size() == 1) {
      return List.of(samples.get(0).pose(), samples.get(0).pose());
    }
    return List.of(samples.get(0).pose(), samples.get(samples.size() - 1).pose());
  }

  private static List<TrajectorySample> synthesizeSamples(
      List<Pose2d> waypoints, double cruiseSpeedMps) {
    List<TrajectorySample> out = new ArrayList<>();
    double elapsed = 0.0;
    for (int i = 0; i < waypoints.size() - 1; i++) {
      Pose2d a = waypoints.get(i);
      Pose2d b = waypoints.get(i + 1);
      double dx = b.getX() - a.getX();
      double dy = b.getY() - a.getY();
      double dist = Math.hypot(dx, dy);
      double dTheta = wrapAngle(b.getRotation().getRadians() - a.getRotation().getRadians());
      double segTime = Math.max(dist / cruiseSpeedMps, Math.abs(dTheta) / Math.PI);
      if (segTime < MIN_DT_SECONDS) {
        if (i == 0) {
          out.add(new TrajectorySample(elapsed, a, new ChassisVelocities(0.0, 0.0, 0.0)));
        }
        continue;
      }
      int steps = Math.max(2, (int) Math.ceil(segTime / 0.02));
      double vx = dist > MIN_SEGMENT_METERS ? dx / segTime : 0.0;
      double vy = dist > MIN_SEGMENT_METERS ? dy / segTime : 0.0;
      double omega = dTheta / segTime;
      int startStep = out.isEmpty() ? 0 : 1;
      for (int s = startStep; s <= steps; s++) {
        double frac = (double) s / steps;
        double t = elapsed + frac * segTime;
        Pose2d pose =
            new Pose2d(
                new Translation2d(lerp(a.getX(), b.getX(), frac), lerp(a.getY(), b.getY(), frac)),
                new Rotation2d(a.getRotation().getRadians() + frac * dTheta));
        boolean isLastPoint = (i == waypoints.size() - 2 && s == steps);
        ChassisVelocities vel =
            isLastPoint
                ? new ChassisVelocities(0.0, 0.0, 0.0)
                : new ChassisVelocities(vx, vy, omega);
        out.add(new TrajectorySample(t, pose, vel));
      }
      elapsed += segTime;
    }
    if (out.isEmpty()) {
      Pose2d p = waypoints.get(0);
      out.add(new TrajectorySample(0.0, p, new ChassisVelocities(0.0, 0.0, 0.0)));
    }
    return List.copyOf(out);
  }

  private static double lerp(double a, double b, double alpha) {
    return a + (b - a) * alpha;
  }

  private static double lerpAngle(double a, double b, double alpha) {
    return a + wrapAngle(b - a) * alpha;
  }

  private static double wrapAngle(double rad) {
    double r = (rad + Math.PI) % (2.0 * Math.PI);
    if (r < 0.0) {
      r += 2.0 * Math.PI;
    }
    return r - Math.PI;
  }
}
