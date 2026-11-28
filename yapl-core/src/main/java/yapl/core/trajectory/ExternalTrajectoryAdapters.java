// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.function.BiFunction;
import java.util.function.DoubleFunction;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.AllianceFlipper;

/**
 * Lightweight adapter factories for wrapping Choreo, PathPlanner, and BLine-style paths into
 * {@link TrajectorySource} without adding compile/runtime JAR dependencies to {@code yapl-core}.
 */
public final class ExternalTrajectoryAdapters {
  private ExternalTrajectoryAdapters() {}

  /**
   * Wraps a Choreo-style {@code sampleAt(double, boolean)} function directly into a {@link
   * TrajectorySource}.
   */
  public static TrajectorySource fromChoreoSampler(
      double totalTimeSeconds, BiFunction<Double, Boolean, Optional<TrajectorySample>> sampleAtFn) {
    validateTotalTime(totalTimeSeconds);
    Objects.requireNonNull(sampleAtFn, "sampleAtFn must not be null");
    return new TrajectorySource() {
      @Override
      public Optional<TrajectorySample> sampleAt(double timestampSeconds, boolean flipForRed) {
        double clamped = Math.clamp(timestampSeconds, 0.0, totalTimeSeconds);
        return sampleAtFn.apply(clamped, flipForRed);
      }

      @Override
      public double totalTimeSeconds() {
        return totalTimeSeconds;
      }
    };
  }

  /**
   * Wraps a blue-origin PathPlanner-style time sampler and applies {@link AllianceFlipper} when
   * {@code flipForRed} is true.
   */
  public static TrajectorySource fromBlueOriginSampler(
      double totalTimeSeconds,
      AllianceFlipper flipper,
      DoubleFunction<Optional<TrajectorySample>> blueSampler) {
    validateTotalTime(totalTimeSeconds);
    Objects.requireNonNull(flipper, "flipper must not be null");
    Objects.requireNonNull(blueSampler, "blueSampler must not be null");
    return new TrajectorySource() {
      @Override
      public Optional<TrajectorySample> sampleAt(double timestampSeconds, boolean flipForRed) {
        double clamped = Math.clamp(timestampSeconds, 0.0, totalTimeSeconds);
        Optional<TrajectorySample> raw = blueSampler.apply(clamped);
        if (raw.isEmpty() || !flipForRed) {
          return raw;
        }
        TrajectorySample s = raw.get();
        Pose2d flippedPose = flipper.flip(s.pose());
        ChassisVelocities flippedVel = flipVelocities(flipper.getMode(), s.fieldVelocities());
        return Optional.of(new TrajectorySample(s.timestampSeconds(), flippedPose, flippedVel));
      }

      @Override
      public double totalTimeSeconds() {
        return totalTimeSeconds;
      }
    };
  }

  /**
   * Converts a BLine-style blue-origin geometric waypoint polyline into a constant-cruise {@link
   * TrajectorySource} for deterministic previewing, replay, or alliance-flipped handoff.
   */
  public static TrajectorySource fromPolylineWaypoints(
      List<Translation2d> blueWaypoints,
      Rotation2d startHeading,
      Rotation2d endHeading,
      double cruiseSpeedMps,
      AllianceFlipper flipper) {
    Objects.requireNonNull(blueWaypoints, "blueWaypoints must not be null");
    Objects.requireNonNull(startHeading, "startHeading must not be null");
    Objects.requireNonNull(endHeading, "endHeading must not be null");
    Objects.requireNonNull(flipper, "flipper must not be null");
    if (blueWaypoints.size() < 2) {
      throw new IllegalArgumentException("blueWaypoints must contain at least 2 points");
    }
    if (!Double.isFinite(cruiseSpeedMps) || cruiseSpeedMps <= 0.0) {
      throw new IllegalArgumentException("cruiseSpeedMps must be positive");
    }

    List<Translation2d> pts = List.copyOf(blueWaypoints);
    double[] cumDist = new double[pts.size()];
    for (int i = 1; i < pts.size(); i++) {
      cumDist[i] = cumDist[i - 1] + pts.get(i - 1).getDistance(pts.get(i));
    }
    double totalDist = cumDist[pts.size() - 1];
    double totalTime = totalDist > 1e-9 ? totalDist / cruiseSpeedMps : 0.0;

    return fromBlueOriginSampler(
        totalTime,
        flipper,
        t -> {
          if (totalTime <= 1e-9) {
            return Optional.of(
                new TrajectorySample(
                    0.0, new Pose2d(pts.get(0), endHeading), new ChassisVelocities()));
          }
          double s = Math.clamp(t * cruiseSpeedMps, 0.0, totalDist);
          int seg = 0;
          while (seg < pts.size() - 2 && cumDist[seg + 1] < s) {
            seg++;
          }
          double segLen = Math.max(1e-9, cumDist[seg + 1] - cumDist[seg]);
          double alpha = Math.clamp((s - cumDist[seg]) / segLen, 0.0, 1.0);
          Translation2d a = pts.get(seg);
          Translation2d b = pts.get(seg + 1);
          Translation2d pos = a.interpolate(b, alpha);
          double frac = totalDist > 1e-9 ? s / totalDist : 1.0;
          Rotation2d heading = startHeading.interpolate(endHeading, frac);
          double dirX = (b.getX() - a.getX()) / segLen;
          double dirY = (b.getY() - a.getY()) / segLen;
          double speed = (t >= totalTime - 1e-9) ? 0.0 : cruiseSpeedMps;
          return Optional.of(
              new TrajectorySample(
                  t,
                  new Pose2d(pos, heading),
                  new ChassisVelocities(dirX * speed, dirY * speed, 0.0)));
        });
  }

  private static ChassisVelocities flipVelocities(
      AllianceFlipper.FlipMode mode, ChassisVelocities v) {
    return switch (mode) {
      case ROTATIONAL_180 -> new ChassisVelocities(-v.vx, -v.vy, v.omega);
      case MIRROR_X -> new ChassisVelocities(-v.vx, v.vy, -v.omega);
      case MIRROR_Y -> new ChassisVelocities(v.vx, -v.vy, -v.omega);
      case NONE -> v;
    };
  }

  private static void validateTotalTime(double totalTimeSeconds) {
    if (!Double.isFinite(totalTimeSeconds) || totalTimeSeconds < 0.0) {
      throw new IllegalArgumentException("totalTimeSeconds must be finite and >= 0");
    }
  }
}
