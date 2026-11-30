// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import java.util.Objects;

/**
 * Resolved, immutable effective configuration handed to a specific pathing library (PathPlanner,
 * BLine, Choreo, or YAPL) after applying any target-specific {@link YaplConfigOverride}.
 *
 * @param target library target this resolved configuration applies to
 * @param physicalSpec effective physical robot specification
 * @param motionProfile effective motion limits and tolerances
 * @param translationPid effective translation PID gains
 * @param rotationPid effective rotation PID gains
 * @param crossTrackPid effective cross-track PID gains (used by BLine and YAPL polyline following)
 */
public record YaplLibraryConfig(
    Target target,
    YaplRobotPhysicalSpec physicalSpec,
    YaplMotionProfile motionProfile,
    YaplPidGains translationPid,
    YaplPidGains rotationPid,
    YaplPidGains crossTrackPid) {

  /** Supported pathing library targets. */
  public enum Target {
    PATHPLANNER,
    BLINE,
    CHOREO,
    YAPL
  }

  public YaplLibraryConfig {
    Objects.requireNonNull(target, "target must not be null");
    Objects.requireNonNull(physicalSpec, "physicalSpec must not be null");
    Objects.requireNonNull(motionProfile, "motionProfile must not be null");
    Objects.requireNonNull(translationPid, "translationPid must not be null");
    Objects.requireNonNull(rotationPid, "rotationPid must not be null");
    Objects.requireNonNull(crossTrackPid, "crossTrackPid must not be null");
  }
}
