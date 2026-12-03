// Copyright (c) 2026 Yet Another Pathing Library (YAPL) Contributors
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
import yapl.core.events.YaplPathEvent;

/**
 * Immutable standalone YAPL path containing Blue-origin waypoints, time-parameterized trajectory
 * samples, and scheduled {@link YaplPathEvent} triggers.
 *
 * <p>{@code YaplPath} implements {@link TrajectorySource} directly so teams can pass any native
 * YAPL Studio path or generically imported path straight into {@code YaplMotionController} or
 * {@code YaplCommands3.followTrajectory(...)}.
 */
public final class YaplPath implements TrajectorySource {
  private static final double DEFAULT_FIELD_LENGTH_METERS = 16.54;
  private static final double DEFAULT_FIELD_WIDTH_METERS = 8.21;
  private static final double MIN_SEGMENT_METERS = 1e-6;
  private static final double MIN_DT_SECONDS = 1e-6;

  private final String name;
  private final List<Pose2d> waypoints;
  private final List<TrajectorySample> samples;
  private final List<YaplPathEvent> events;
  private final double cruiseSpeedMps;
  private final AllianceFlipper allianceFlipper;

  /**
   * Creates a standalone {@link YaplPath}.
   *
   * @param name human-readable path name
   * @param waypoints ordered Blue-origin waypoints (at least 2)
   * @param samples ordered time-stamped Blue-origin samples (if empty, synthesized from waypoints)
   * @param events scheduled path events attached to this path
   * @param cruiseSpeedMps nominal cruise speed in m/s used when synthesizing samples
   * @param allianceFlipper flipper used when {@code flipForRed} is true
   */
  public YaplPath(
      String name,
      List<Pose2d> waypoints,
      List<TrajectorySample> samples,
      List<YaplPathEvent> events,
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
            "YaplPath requires at least 2 waypoints when samples are empty");
      }
      this.waypoints = List.copyOf(waypoints);
      this.samples = synthesizeSamples(this.waypoints, cruiseSpeedMps);
    }
  }

  /** Returns the human-readable path name. */
  public String name() {
    return name;
  }

  /** Returns the immutable Blue-origin waypoints. */
  public List<Pose2d> waypoints() {
    return waypoints;
  }

  /** Returns the immutable Blue-origin trajectory samples. */
  public List<TrajectorySample> samples() {
    return samples;
  }

  /** Returns the immutable list of scheduled {@link YaplPathEvent} triggers. */
  public List<YaplPathEvent> events() {
    return events;
  }

  /** Returns the nominal cruise speed in m/s. */
  public double cruiseSpeedMps() {
    return cruiseSpeedMps;
  }

  /** Returns a copy of this path configured with a custom {@link AllianceFlipper}. */
  public YaplPath withAllianceFlipper(AllianceFlipper flipper) {
    Objects.requireNonNull(flipper, "flipper must not be null");
    return new YaplPath(name, waypoints, samples, events, cruiseSpeedMps, flipper);
  }

  /** Returns a copy of this path with additional or replaced {@link YaplPathEvent} triggers. */
  public YaplPath withEvents(List<YaplPathEvent> updatedEvents) {
    Objects.requireNonNull(updatedEvents, "updatedEvents must not be null");
    return new YaplPath(name, waypoints, samples, updatedEvents, cruiseSpeedMps, allianceFlipper);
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
        lerpAngle(
            a.pose().getRotation().getRadians(), b.pose().getRotation().getRadians(), alpha);
    double vx =
        lerp(
            a.feedforwardVelocity().vxMetersPerSecond,
            b.feedforwardVelocity().vxMetersPerSecond,
            alpha);
    double vy =
        lerp(
            a.feedforwardVelocity().vyMetersPerSecond,
            b.feedforwardVelocity().vyMetersPerSecond,
            alpha);
    double omega =
        lerp(
            a.feedforwardVelocity().omegaRadiansPerSecond,
            b.feedforwardVelocity().omegaRadiansPerSecond,
            alpha);
    return new TrajectorySample(
        t, new Pose2d(x, y, new Rotation2d(heading)), new ChassisVelocities(vx, vy, omega));
  }

  static TrajectorySample flipSample(TrajectorySample blue, AllianceFlipper flipper) {
    Pose2d flippedPose = flipper.flip(blue.pose());
    ChassisVelocities v = blue.feedforwardVelocity();
    ChassisVelocities flippedVel;
    if (flipper.getMode() == AllianceFlipper.FlipMode.ROTATIONAL_180) {
      flippedVel =
          new ChassisVelocities(
              -v.vxMetersPerSecond, -v.vyMetersPerSecond, v.omegaRadiansPerSecond);
    } else {
      flippedVel =
          new ChassisVelocities(
              -v.vxMetersPerSecond, v.vyMetersPerSecond, -v.omegaRadiansPerSecond);
    }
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
