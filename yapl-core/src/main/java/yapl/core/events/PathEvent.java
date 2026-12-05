// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.events;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Seconds;

import java.util.Objects;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

/**
 * Immutable event marker describing when a named mechanism action should fire along a YAPL path.
 *
 * <p>Supports four trigger modes progress-based ({@link TriggerType#PROGRESS_RATIO}), distance-to-
 * goal ({@link TriggerType#REMAINING_DISTANCE_METERS}), time-based ({@link TriggerType#ELAPSED_TIME}),
 * and field-zone ({@link TriggerType#POSE_RADIUS}).
 */
public record PathEvent(
    String eventName,
    TriggerType triggerType,
    double threshold,
    Pose2d triggerPose,
    double poseRadiusMeters) {

  /** Supported path-event trigger conditions. */
  public enum TriggerType {
    PROGRESS_RATIO,
    REMAINING_DISTANCE_METERS,
    ELAPSED_TIME,
    POSE_RADIUS
  }

  public PathEvent {
    Objects.requireNonNull(eventName, "eventName must not be null");
    if (eventName.isBlank()) {
      throw new IllegalArgumentException("eventName must not be blank");
    }
    Objects.requireNonNull(triggerType, "triggerType must not be null");
    if (!Double.isFinite(threshold)) {
      throw new IllegalArgumentException("threshold must be finite");
    }
    if (triggerType == TriggerType.PROGRESS_RATIO && (threshold < 0.0 || threshold > 1.0)) {
      throw new IllegalArgumentException("progress ratio must be in [0.0, 1.0]");
    }
    if (triggerType == TriggerType.REMAINING_DISTANCE_METERS && threshold < 0.0) {
      throw new IllegalArgumentException("remaining distance must be >= 0.0");
    }
    if (triggerType == TriggerType.ELAPSED_TIME && threshold < 0.0) {
      throw new IllegalArgumentException("elapsed time must be >= 0.0");
    }
    if (triggerType == TriggerType.POSE_RADIUS) {
      Objects.requireNonNull(triggerPose, "triggerPose must not be null for POSE_RADIUS");
      if (!Double.isFinite(poseRadiusMeters) || poseRadiusMeters <= 0.0) {
        throw new IllegalArgumentException("poseRadiusMeters must be positive and finite");
      }
    }
  }

  /** Fires once normalized path progress (t-ratio) reaches {@code tRatio} in {@code [0, 1]}. */
  public static PathEvent atProgress(double tRatio, String eventName) {
    return new PathEvent(eventName, TriggerType.PROGRESS_RATIO, tRatio, null, 0.0);
  }

  /** Fires once remaining distance to goal drops to {@code metersFromGoal} or less. */
  public static PathEvent atRemainingDistance(double metersFromGoal, String eventName) {
    return new PathEvent(
        eventName, TriggerType.REMAINING_DISTANCE_METERS, metersFromGoal, null, 0.0);
  }

  /** Fires once path elapsed time reaches {@code elapsedSeconds} or more. */
  public static PathEvent atTime(double elapsedSeconds, String eventName) {
    return new PathEvent(eventName, TriggerType.ELAPSED_TIME, elapsedSeconds, null, 0.0);
  }

  /** Fires once remaining distance to goal drops to {@code distanceFromGoal} or less. */
  public static PathEvent atRemainingDistance(Distance distanceFromGoal, String eventName) {
    Objects.requireNonNull(distanceFromGoal, "distanceFromGoal must not be null");
    return atRemainingDistance(distanceFromGoal.in(Meters), eventName);
  }

  /** Fires once path elapsed time reaches {@code elapsedTime} or more. */
  public static PathEvent atTime(Time elapsedTime, String eventName) {
    Objects.requireNonNull(elapsedTime, "elapsedTime must not be null");
    return atTime(elapsedTime.in(Seconds), eventName);
  }

  /** Fires once robot translation enters {@code radiusMeters} of {@code triggerPose}. */
  public static PathEvent atPose(Pose2d triggerPose, double radiusMeters, String eventName) {
    return new PathEvent(eventName, TriggerType.POSE_RADIUS, 0.0, triggerPose, radiusMeters);
  }

  /** Fires once robot translation enters {@code radius} of {@code triggerPose}. */
  public static PathEvent atPose(Pose2d triggerPose, Distance radius, String eventName) {
    Objects.requireNonNull(radius, "radius must not be null");
    return atPose(triggerPose, radius.in(Meters), eventName);
  }

  /** Evaluates whether this event's trigger condition is satisfied on the current tick. */
  public boolean isTriggered(
      double progressRatio, double remainingDistanceMeters, double elapsedSeconds, Pose2d pose) {
    return switch (triggerType) {
      case PROGRESS_RATIO -> Double.isFinite(progressRatio) && progressRatio >= threshold;
      case REMAINING_DISTANCE_METERS ->
          Double.isFinite(remainingDistanceMeters) && remainingDistanceMeters <= threshold;
      case ELAPSED_TIME -> Double.isFinite(elapsedSeconds) && elapsedSeconds >= threshold;
      case POSE_RADIUS ->
          pose != null
              && pose.getTranslation().getDistance(triggerPose.getTranslation())
                  <= poseRadiusMeters;
    };
  }
}
