// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.nav;

/**
 * Immutable configuration for dynamic obstacle avoidance, detour-vs-push-through arbitration, and
 * stuck-progress recovery. Ships with field-tested defaults and supports per-field builder
 * overrides.
 */
public record DynamicAvoidanceConfig(
    double maxDetourOverheadMeters,
    boolean avoidAllies,
    double robotInflationMeters,
    double replanCooldownSec,
    double stuckWindowSec,
    double minProgressMeters,
    double escapeDurationSec) {

  public static final double DEFAULT_MAX_DETOUR_OVERHEAD_METERS = 2.8;
  public static final boolean DEFAULT_AVOID_ALLIES = true;
  public static final double DEFAULT_ROBOT_INFLATION_METERS = 0.58;
  public static final double DEFAULT_REPLAN_COOLDOWN_SEC = 0.25;
  public static final double DEFAULT_STUCK_WINDOW_SEC = 0.90;
  public static final double DEFAULT_MIN_PROGRESS_METERS = 0.35;
  public static final double DEFAULT_ESCAPE_DURATION_SEC = 0.75;

  public DynamicAvoidanceConfig {
    if (!Double.isFinite(maxDetourOverheadMeters) || maxDetourOverheadMeters < 0.0) {
      throw new IllegalArgumentException("maxDetourOverheadMeters must be finite and >= 0");
    }
    if (!Double.isFinite(robotInflationMeters) || robotInflationMeters <= 0.0) {
      throw new IllegalArgumentException("robotInflationMeters must be finite and > 0");
    }
    if (!Double.isFinite(replanCooldownSec) || replanCooldownSec < 0.0) {
      throw new IllegalArgumentException("replanCooldownSec must be finite and >= 0");
    }
    if (!Double.isFinite(stuckWindowSec) || stuckWindowSec <= 0.0) {
      throw new IllegalArgumentException("stuckWindowSec must be finite and > 0");
    }
    if (!Double.isFinite(minProgressMeters) || minProgressMeters < 0.0) {
      throw new IllegalArgumentException("minProgressMeters must be finite and >= 0");
    }
    if (!Double.isFinite(escapeDurationSec) || escapeDurationSec < 0.0) {
      throw new IllegalArgumentException("escapeDurationSec must be finite and >= 0");
    }
  }

  /** Returns the default dynamic avoidance configuration. */
  public static DynamicAvoidanceConfig defaults() {
    return builder().build();
  }

  /** Returns a mutable builder pre-populated with field-tested defaults. */
  public static Builder builder() {
    return new Builder();
  }

  /** Returns a builder pre-populated with this configuration's values for targeted overrides. */
  public Builder toBuilder() {
    return new Builder()
        .maxDetourOverheadMeters(maxDetourOverheadMeters)
        .avoidAllies(avoidAllies)
        .robotInflationMeters(robotInflationMeters)
        .replanCooldownSec(replanCooldownSec)
        .stuckWindowSec(stuckWindowSec)
        .minProgressMeters(minProgressMeters)
        .escapeDurationSec(escapeDurationSec);
  }

  /** Fluent builder for {@link DynamicAvoidanceConfig}. */
  public static final class Builder {
    private double maxDetourOverheadMeters = DEFAULT_MAX_DETOUR_OVERHEAD_METERS;
    private boolean avoidAllies = DEFAULT_AVOID_ALLIES;
    private double robotInflationMeters = DEFAULT_ROBOT_INFLATION_METERS;
    private double replanCooldownSec = DEFAULT_REPLAN_COOLDOWN_SEC;
    private double stuckWindowSec = DEFAULT_STUCK_WINDOW_SEC;
    private double minProgressMeters = DEFAULT_MIN_PROGRESS_METERS;
    private double escapeDurationSec = DEFAULT_ESCAPE_DURATION_SEC;

    private Builder() {}

    /**
     * Maximum extra path length (meters) tolerated to route around dynamic robots before pushing
     * through along the static-only shortest path (default: 2.8 m).
     */
    public Builder maxDetourOverheadMeters(double maxDetourOverheadMeters) {
      this.maxDetourOverheadMeters = maxDetourOverheadMeters;
      return this;
    }

    /** Whether alliance partner robots are treated as dynamic obstacles (default: true). */
    public Builder avoidAllies(boolean avoidAllies) {
      this.avoidAllies = avoidAllies;
      return this;
    }

    /** Dynamic obstacle stamping radius in meters for other robots (default: 0.58 m). */
    public Builder robotInflationMeters(double robotInflationMeters) {
      this.robotInflationMeters = robotInflationMeters;
      return this;
    }

    /** Minimum interval in seconds between obstacle-triggered replans (default: 0.25 s). */
    public Builder replanCooldownSec(double replanCooldownSec) {
      this.replanCooldownSec = replanCooldownSec;
      return this;
    }

    /** Window in seconds over which progress is checked for stall recovery (default: 0.90 s). */
    public Builder stuckWindowSec(double stuckWindowSec) {
      this.stuckWindowSec = stuckWindowSec;
      return this;
    }

    /** Minimum displacement in meters expected within {@code stuckWindowSec} (default: 0.35 m). */
    public Builder minProgressMeters(double minProgressMeters) {
      this.minProgressMeters = minProgressMeters;
      return this;
    }

    /** Duration in seconds to hold an unstuck escape waypoint (default: 0.75 s). */
    public Builder escapeDurationSec(double escapeDurationSec) {
      this.escapeDurationSec = escapeDurationSec;
      return this;
    }

    public DynamicAvoidanceConfig build() {
      return new DynamicAvoidanceConfig(
          maxDetourOverheadMeters,
          avoidAllies,
          robotInflationMeters,
          replanCooldownSec,
          stuckWindowSec,
          minProgressMeters,
          escapeDurationSec);
    }
  }
}
