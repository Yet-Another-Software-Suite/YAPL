// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import java.util.Objects;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** Immutable field-relative trajectory sample at a specific timestamp. */
public record TrajectorySample(
    double timestampSeconds, Pose2d pose, ChassisVelocities fieldVelocities) {
  public TrajectorySample {
    if (!Double.isFinite(timestampSeconds) || timestampSeconds < 0.0) {
      throw new IllegalArgumentException(
          "timestampSeconds must be finite and >= 0, got " + timestampSeconds);
    }
    Objects.requireNonNull(pose, "pose must not be null");
    Objects.requireNonNull(fieldVelocities, "fieldVelocities must not be null");
    if (!Double.isFinite(pose.getX())
        || !Double.isFinite(pose.getY())
        || !Double.isFinite(pose.getRotation().getCos())
        || !Double.isFinite(pose.getRotation().getSin())) {
      throw new IllegalArgumentException("pose coordinates and heading must be finite");
    }
    if (!Double.isFinite(fieldVelocities.vx)
        || !Double.isFinite(fieldVelocities.vy)
        || !Double.isFinite(fieldVelocities.omega)) {
      throw new IllegalArgumentException("fieldVelocities must be finite");
    }
  }
}
