// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;

/**
 * Library-agnostic trajectory source contract so YAPL can execute external trajectory generators, external path generators, external polyline planners, or
 * custom trajectories without depending on third-party runtime JARs.
 */
public interface TrajectorySource {
  Optional<TrajectorySample> sampleAt(double timestampSeconds, boolean flipForRed);

  double totalTimeSeconds();

  default Optional<Pose2d> initialPose(boolean flipForRed) {
    return sampleAt(0.0, flipForRed).map(TrajectorySample::pose);
  }

  default Optional<Pose2d> finalPose(boolean flipForRed) {
    return sampleAt(totalTimeSeconds(), flipForRed).map(TrajectorySample::pose);
  }
}
