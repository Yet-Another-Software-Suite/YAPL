// Copyright (c) 2026 Yet Another Pathing Library (YAPL) Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.nav;

/**
 * Immutable configuration for {@link DynamicPathFollower} with sensible FRC swerve defaults and
 * fluent builder overrides.
 */
public record DynamicPathFollowerConfig(
    double maxLinearSpeedMps,
    double minCruiseSpeedMps,
    double cruiseSpeedGain,
    double waypointHandoffRadiusMeters,
    double goalDriftReplanMeters,
    double blockingCorridorRadiusMeters,
    double finalSlowdownRadiusMeters,
    double goalToleranceMeters,
    double finalRampGain,
    double bypassCommitSec,
    double cbfObstacleRadiusMeters,
    double cbfMaxClosingSpeedMps,
    double cbfSlackMeters,
    boolean enableCbfFilter) {

  public static final double DEFAULT_MAX_LINEAR_SPEED_MPS = 4.6;
  public static final double DEFAULT_MIN_CRUISE_SPEED_MPS = 1.8;
  public static final double DEFAULT_CRUISE_SPEED_GAIN = 3.8;
  public static final double DEFAULT_WAYPOINT_HANDOFF_RADIUS_METERS = 0.75;
  public static final double DEFAULT_GOAL_DRIFT_REPLAN_METERS = 0.85;
  public static final double DEFAULT_BLOCKING_CORRIDOR_RADIUS_METERS = 0.95;
  public static final double DEFAULT_FINAL_SLOWDOWN_RADIUS_METERS = 0.65;
  public static final double DEFAULT_GOAL_TOLERANCE_METERS = 0.16;
  public static final double DEFAULT_FINAL_RAMP_GAIN = 2.8;
  public static final double DEFAULT_BYPASS_COMMIT_SEC = 1.6;
  public static final double DEFAULT_CBF_OBSTACLE_RADIUS_METERS = 0.42;
  public static final double DEFAULT_CBF_MAX_CLOSING_SPEED_MPS = 1.4;
  public static final double DEFAULT_CBF_SLACK_METERS = 0.04;

  public DynamicPathFollowerConfig {
    if (maxLinearSpeedMps <= 0.0) {
      throw new IllegalArgumentException("maxLinearSpeedMps must be > 0");
    }
    if (minCruiseSpeedMps < 0.0 || minCruiseSpeedMps > maxLinearSpeedMps) {
      throw new IllegalArgumentException("minCruiseSpeedMps must be in [0, maxLinearSpeedMps]");
    }
    if (waypointHandoffRadiusMeters <= 0.0) {
      throw new IllegalArgumentException("waypointHandoffRadiusMeters must be > 0");
    }
    if (goalToleranceMeters < 0.0) {
      throw new IllegalArgumentException("goalToleranceMeters must be >= 0");
    }
  }

  public static DynamicPathFollowerConfig defaults() {
    return new DynamicPathFollowerConfig(
        DEFAULT_MAX_LINEAR_SPEED_MPS,
        DEFAULT_MIN_CRUISE_SPEED_MPS,
        DEFAULT_CRUISE_SPEED_GAIN,
        DEFAULT_WAYPOINT_HANDOFF_RADIUS_METERS,
        DEFAULT_GOAL_DRIFT_REPLAN_METERS,
        DEFAULT_BLOCKING_CORRIDOR_RADIUS_METERS,
        DEFAULT_FINAL_SLOWDOWN_RADIUS_METERS,
        DEFAULT_GOAL_TOLERANCE_METERS,
        DEFAULT_FINAL_RAMP_GAIN,
        DEFAULT_BYPASS_COMMIT_SEC,
        DEFAULT_CBF_OBSTACLE_RADIUS_METERS,
        DEFAULT_CBF_MAX_CLOSING_SPEED_MPS,
        DEFAULT_CBF_SLACK_METERS,
        true);
  }

  public static Builder builder() {
    return new Builder();
  }

  public Builder toBuilder() {
    return new Builder()
        .maxLinearSpeedMps(maxLinearSpeedMps)
        .minCruiseSpeedMps(minCruiseSpeedMps)
        .cruiseSpeedGain(cruiseSpeedGain)
        .waypointHandoffRadiusMeters(waypointHandoffRadiusMeters)
        .goalDriftReplanMeters(goalDriftReplanMeters)
        .blockingCorridorRadiusMeters(blockingCorridorRadiusMeters)
        .finalSlowdownRadiusMeters(finalSlowdownRadiusMeters)
        .goalToleranceMeters(goalToleranceMeters)
        .finalRampGain(finalRampGain)
        .bypassCommitSec(bypassCommitSec)
        .cbfObstacleRadiusMeters(cbfObstacleRadiusMeters)
        .cbfMaxClosingSpeedMps(cbfMaxClosingSpeedMps)
        .cbfSlackMeters(cbfSlackMeters)
        .enableCbfFilter(enableCbfFilter);
  }

  public static final class Builder {
    private double maxLinearSpeedMps = DEFAULT_MAX_LINEAR_SPEED_MPS;
    private double minCruiseSpeedMps = DEFAULT_MIN_CRUISE_SPEED_MPS;
    private double cruiseSpeedGain = DEFAULT_CRUISE_SPEED_GAIN;
    private double waypointHandoffRadiusMeters = DEFAULT_WAYPOINT_HANDOFF_RADIUS_METERS;
    private double goalDriftReplanMeters = DEFAULT_GOAL_DRIFT_REPLAN_METERS;
    private double blockingCorridorRadiusMeters = DEFAULT_BLOCKING_CORRIDOR_RADIUS_METERS;
    private double finalSlowdownRadiusMeters = DEFAULT_FINAL_SLOWDOWN_RADIUS_METERS;
    private double goalToleranceMeters = DEFAULT_GOAL_TOLERANCE_METERS;
    private double finalRampGain = DEFAULT_FINAL_RAMP_GAIN;
    private double bypassCommitSec = DEFAULT_BYPASS_COMMIT_SEC;
    private double cbfObstacleRadiusMeters = DEFAULT_CBF_OBSTACLE_RADIUS_METERS;
    private double cbfMaxClosingSpeedMps = DEFAULT_CBF_MAX_CLOSING_SPEED_MPS;
    private double cbfSlackMeters = DEFAULT_CBF_SLACK_METERS;
    private boolean enableCbfFilter = true;

    private Builder() {}

    public Builder maxLinearSpeedMps(double v) {
      this.maxLinearSpeedMps = v;
      return this;
    }

    public Builder minCruiseSpeedMps(double v) {
      this.minCruiseSpeedMps = v;
      return this;
    }

    public Builder cruiseSpeedGain(double v) {
      this.cruiseSpeedGain = v;
      return this;
    }

    public Builder waypointHandoffRadiusMeters(double v) {
      this.waypointHandoffRadiusMeters = v;
      return this;
    }

    public Builder goalDriftReplanMeters(double v) {
      this.goalDriftReplanMeters = v;
      return this;
    }

    public Builder blockingCorridorRadiusMeters(double v) {
      this.blockingCorridorRadiusMeters = v;
      return this;
    }

    public Builder finalSlowdownRadiusMeters(double v) {
      this.finalSlowdownRadiusMeters = v;
      return this;
    }

    public Builder goalToleranceMeters(double v) {
      this.goalToleranceMeters = v;
      return this;
    }

    public Builder finalRampGain(double v) {
      this.finalRampGain = v;
      return this;
    }

    public Builder bypassCommitSec(double v) {
      this.bypassCommitSec = v;
      return this;
    }

    public Builder cbfObstacleRadiusMeters(double v) {
      this.cbfObstacleRadiusMeters = v;
      return this;
    }

    public Builder cbfMaxClosingSpeedMps(double v) {
      this.cbfMaxClosingSpeedMps = v;
      return this;
    }

    public Builder cbfSlackMeters(double v) {
      this.cbfSlackMeters = v;
      return this;
    }

    public Builder enableCbfFilter(boolean v) {
      this.enableCbfFilter = v;
      return this;
    }

    public DynamicPathFollowerConfig build() {
      return new DynamicPathFollowerConfig(
          maxLinearSpeedMps,
          minCruiseSpeedMps,
          cruiseSpeedGain,
          waypointHandoffRadiusMeters,
          goalDriftReplanMeters,
          blockingCorridorRadiusMeters,
          finalSlowdownRadiusMeters,
          goalToleranceMeters,
          finalRampGain,
          bypassCommitSec,
          cbfObstacleRadiusMeters,
          cbfMaxClosingSpeedMps,
          cbfSlackMeters,
          enableCbfFilter);
    }
  }
}
