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
import yapl.core.control.PathSpeedLimits;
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
  private static final double SAMPLE_PERIOD_SECONDS = 0.02;

  /**
   * Acceleration in m/s^2 used to time synthesized samples when none is given: speeding up from
   * the start, slowing for corners, and stopping at the end.
   */
  public static final double DEFAULT_ACCEL_MPS2 = 3.0;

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
    this(name, waypoints, samples, events, cruiseSpeedMps, DEFAULT_ACCEL_MPS2, allianceFlipper);
  }

  /**
   * Creates a standalone {@link AutoPath} whose synthesized samples speed up and slow down at
   * {@code accelMps2}.
   *
   * @param name human-readable path name
   * @param waypoints ordered Blue-alliance waypoints (at least 2)
   * @param samples ordered time-stamped Blue-alliance samples (if empty, synthesized from waypoints)
   * @param events scheduled path events attached to this path
   * @param cruiseSpeedMps top speed in m/s used when synthesizing samples
   * @param accelMps2 acceleration in m/s^2 used when synthesizing samples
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
      double accelMps2,
      AllianceFlipper allianceFlipper) {
    this(name, waypoints, samples, events, cruiseSpeedMps, accelMps2, null, allianceFlipper);
  }

  /**
   * Same, with a top speed for each waypoint. A segment uses the lower speed of its two ends.
   *
   * @param waypointMaxMps top speed at each waypoint in m/s, or {@code null} for no extra limits
   */
  AutoPath(
      String name,
      List<Pose2d> waypoints,
      List<TrajectorySample> samples,
      List<PathEvent> events,
      double cruiseSpeedMps,
      double accelMps2,
      double[] waypointMaxMps,
      AllianceFlipper allianceFlipper) {
    if (!Double.isFinite(accelMps2) || accelMps2 <= 0.0) {
      throw new IllegalArgumentException("accelMps2 must be positive and finite, got " + accelMps2);
    }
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
    validateEvents(events);
    validateWaypoints(waypoints);
    this.events = List.copyOf(events);

    if (!samples.isEmpty()) {
      validateSamples(samples);
      this.samples = List.copyOf(samples);
      this.waypoints =
          waypoints.size() >= 2 ? List.copyOf(waypoints) : extractBoundaryWaypoints(this.samples);
    } else {
      if (waypoints.size() < 2) {
        throw new IllegalArgumentException(
            "AutoPath requires at least 2 waypoints when samples are empty");
      }
      this.waypoints = List.copyOf(waypoints);
      this.samples = synthesizeSamples(this.waypoints, cruiseSpeedMps, accelMps2, waypointMaxMps);
    }
  }

  private static void validateEvents(List<PathEvent> events) {
    for (int i = 0; i < events.size(); i++) {
      if (events.get(i) == null) {
        throw new IllegalArgumentException("events[" + i + "] must not be null");
      }
    }
  }

  private static void validateWaypoints(List<Pose2d> waypoints) {
    for (int i = 0; i < waypoints.size(); i++) {
      Pose2d pose = waypoints.get(i);
      if (pose == null) {
        throw new IllegalArgumentException("waypoints[" + i + "] must not be null");
      }
      if (!Double.isFinite(pose.getX())
          || !Double.isFinite(pose.getY())
          || !Double.isFinite(pose.getRotation().getCos())
          || !Double.isFinite(pose.getRotation().getSin())) {
        throw new IllegalArgumentException(
            "waypoints[" + i + "] coordinates and heading must be finite");
      }
    }
  }

  private static void validateSamples(List<TrajectorySample> samples) {
    for (int i = 0; i < samples.size(); i++) {
      TrajectorySample sample = samples.get(i);
      if (sample == null) {
        throw new IllegalArgumentException("samples[" + i + "] must not be null");
      }
      if (i > 0 && sample.timestampSeconds() < samples.get(i - 1).timestampSeconds()) {
        throw new IllegalArgumentException(
            "Non-monotonic sample timestamp at samples["
                + i
                + "]: "
                + sample.timestampSeconds()
                + "s < previous "
                + samples.get(i - 1).timestampSeconds()
                + "s");
      }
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
    return new TrajectorySample(
        blue.timestampSeconds(), flipper.flip(blue.pose()), flipper.flip(blue.fieldVelocities()));
  }

  private static List<Pose2d> extractBoundaryWaypoints(List<TrajectorySample> samples) {
    if (samples.size() == 1) {
      return List.of(samples.get(0).pose(), samples.get(0).pose());
    }
    return List.of(samples.get(0).pose(), samples.get(samples.size() - 1).pose());
  }

  /**
   * Times the waypoints like a robot would drive them: speeding up from rest at {@code accelMps2},
   * never faster than {@code cruiseSpeedMps}, slowing for each corner (see {@link
   * PathSpeedLimits#cornerSpeedAt}) and stopping at the last waypoint. Heading changes are spread over
   * each segment, at no more than half a turn per second.
   */
  private static List<TrajectorySample> synthesizeSamples(
      List<Pose2d> waypoints, double cruiseSpeedMps, double accelMps2, double[] waypointMaxMps) {
    int n = waypoints.size();
    // Speed allowed at each waypoint: 0 at both ends, the corner limit in between, then lowered so
    // the robot can reach (and leave) every waypoint at that speed.
    double[] len = new double[n - 1];
    double[] cap = new double[n - 1];
    for (int i = 0; i < n - 1; i++) {
      Pose2d a = waypoints.get(i);
      Pose2d b = waypoints.get(i + 1);
      len[i] = a.getTranslation().getDistance(b.getTranslation());
      double dTheta =
          Math.abs(wrapAngle(b.getRotation().getRadians() - a.getRotation().getRadians()));
      cap[i] = dTheta > 1e-9 ? Math.min(cruiseSpeedMps, len[i] * Math.PI / dTheta) : cruiseSpeedMps;
      if (waypointMaxMps != null) {
        cap[i] = Math.min(cap[i], Math.min(waypointMaxMps[i], waypointMaxMps[i + 1]));
      }
    }
    List<Translation2d> points = waypoints.stream().map(Pose2d::getTranslation).toList();
    double[] v = new double[n];
    for (int i = 1; i < n - 1; i++) {
      v[i] =
          Math.min(
              Math.min(cap[i - 1], cap[i]),
              PathSpeedLimits.cornerSpeedAt(points, i, cruiseSpeedMps, accelMps2));
    }
    for (int i = 1; i < n; i++) {
      v[i] = Math.min(v[i], PathSpeedLimits.brakingSpeed(v[i - 1], len[i - 1], accelMps2));
    }
    for (int i = n - 2; i >= 0; i--) {
      v[i] = Math.min(v[i], PathSpeedLimits.brakingSpeed(v[i + 1], len[i], accelMps2));
    }

    List<TrajectorySample> out = new ArrayList<>();
    out.add(new TrajectorySample(0.0, waypoints.get(0), new ChassisVelocities(0.0, 0.0, 0.0)));
    double t = 0.0;
    for (int i = 0; i < n - 1; i++) {
      Pose2d a = waypoints.get(i);
      Pose2d b = waypoints.get(i + 1);
      double dTheta = wrapAngle(b.getRotation().getRadians() - a.getRotation().getRadians());
      if (len[i] < MIN_SEGMENT_METERS) {
        // Turn in place at half a turn per second.
        double turnTime = Math.abs(dTheta) / Math.PI;
        int steps = (int) Math.ceil(turnTime / SAMPLE_PERIOD_SECONDS);
        for (int k = 1; k <= steps; k++) {
          double frac = (double) k / steps;
          double omega = k == steps ? 0.0 : Math.copySign(Math.PI, dTheta);
          out.add(
              new TrajectorySample(
                  t + frac * turnTime,
                  new Pose2d(
                      a.getTranslation(),
                      new Rotation2d(a.getRotation().getRadians() + frac * dTheta)),
                  new ChassisVelocities(0.0, 0.0, omega)));
        }
        t += turnTime;
        continue;
      }
      double ux = (b.getX() - a.getX()) / len[i];
      double uy = (b.getY() - a.getY()) / len[i];
      double minStep = 0.5 * accelMps2 * SAMPLE_PERIOD_SECONDS * SAMPLE_PERIOD_SECONDS;
      double speed = v[i];
      double d = 0.0;
      while (d < len[i] - 1e-9) {
        // Speed up (at most accelMps2), but never past the cruise cap or faster than lets the
        // robot brake for the next waypoint's speed.
        double next = Math.min(cap[i], speed + accelMps2 * SAMPLE_PERIOD_SECONDS);
        double ahead = d + 0.5 * (speed + next) * SAMPLE_PERIOD_SECONDS;
        next = Math.min(next, PathSpeedLimits.brakingSpeed(v[i + 1], len[i] - ahead, accelMps2));
        double step = Math.max(0.5 * (speed + next) * SAMPLE_PERIOD_SECONDS, minStep);
        double dt = SAMPLE_PERIOD_SECONDS;
        if (d + step >= len[i] - 1e-9) {
          // The last bit of the segment, covered at the average of the two speeds.
          double left = len[i] - d;
          next = v[i + 1];
          dt = 2.0 * left / Math.max(speed + next, minStep / SAMPLE_PERIOD_SECONDS);
          step = left;
        }
        d += step;
        t += dt;
        speed = next;
        double frac = Math.min(1.0, d / len[i]);
        boolean last = i == n - 2 && d >= len[i] - 1e-9;
        double sampleSpeed = last ? 0.0 : speed;
        Pose2d pose =
            new Pose2d(
                new Translation2d(lerp(a.getX(), b.getX(), frac), lerp(a.getY(), b.getY(), frac)),
                new Rotation2d(a.getRotation().getRadians() + frac * dTheta));
        out.add(
            new TrajectorySample(
                t,
                pose,
                new ChassisVelocities(
                    ux * sampleSpeed, uy * sampleSpeed, dTheta / len[i] * sampleSpeed)));
      }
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
