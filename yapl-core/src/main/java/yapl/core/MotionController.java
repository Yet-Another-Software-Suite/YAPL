// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.OptionalDouble;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.wpilib.datalog.DataLog;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.Pathfinder;
import yapl.core.safety.CbfObstacleFilter;
import yapl.core.safety.CbfObstacleFilter.CircularObstacle;
import yapl.core.telemetry.PathingTelemetry;
import yapl.core.telemetry.TelemetryVerbosity;
import yapl.core.trajectory.TrajectorySample;
import yapl.core.trajectory.TrajectorySource;

/**
 * Pure state-machine 3-layer motion controller (Global Pathfinder -> Geometric Polyline Follower ->
 * Polar Close-In Aligner) plus external {@link TrajectorySource} tracking, CBF obstacle filtering,
 * cross-backend rotation overrides, alliance flipping, stall timeouts, and YAMS-style {@link
 * #updateTelemetry()} publishing and live tuning.
 *
 * <p>Robot poses, goals, obstacles, the pathfinder's grid, and the {@link AllianceFlipper} must all
 * use the same {@link FieldCoordinateSystem}. The default for the grid and the flipper is {@link
 * FieldCoordinateSystem#CENTER_RED}.
 */
public final class MotionController {
  public enum MotionState {
    IDLE,
    FOLLOWING_POLYLINE,
    FOLLOWING_TRAJECTORY,
    CLOSE_IN_ALIGN,
    ARRIVED,
    STALLED,
    NO_PATH
  }

  private static final double STALL_PROGRESS_EPSILON_METERS = 0.02;
  private static final double TRAJECTORY_POS_KP = 3.0;
  private static final double TRAJECTORY_HEADING_KP = 5.0;
  private static final double TRAJECTORY_END_AT_REST_MPS = 0.05;

  /** A trajectory never lets its target get further ahead than this, unless the radius is larger. */
  private static final double TRAJECTORY_MIN_LEAD_METERS = 0.5;

  /** Below this share of normal speed, a trajectory clock counts as waiting for the robot. */
  private static final double TRAJECTORY_WAITING_RATE = 0.1;

  private final Pathfinder pathfinder;
  private final PolylineFollower polylineFollower;
  private final PolarDriveToPose closeInAligner;
  private final CbfObstacleFilter cbfFilter;
  private final AllianceFlipper allianceFlipper;
  private final BooleanSupplier shouldFlipAlliance;

  private MotionState state = MotionState.IDLE;
  private Pose2d activeGoal = new Pose2d();
  private Pose2d lastCurrentPose = new Pose2d();
  private ChassisVelocities lastCommandedVelocities = new ChassisVelocities(0.0, 0.0, 0.0);
  private MotionConstraints activeConstraints = MotionConstraints.defaultSwerve();
  private Supplier<OptionalDouble> rotationOverride = OptionalDouble::empty;
  private List<CircularObstacle> dynamicObstacles = List.of();
  private PathingTelemetry telemetry = null;

  private TrajectorySource activeTrajectory;
  private double trajectoryElapsedSeconds;
  private double trajectoryClockRate = 1.0;
  private double bestDistanceMeters = Double.POSITIVE_INFINITY;
  private double bestHeadingErrorRad = Double.POSITIVE_INFINITY;
  private double stallTimerSeconds;

  public MotionController(
      Pathfinder pathfinder,
      PolylineFollower polylineFollower,
      PolarDriveToPose closeInAligner,
      CbfObstacleFilter cbfFilter,
      AllianceFlipper allianceFlipper,
      BooleanSupplier shouldFlipAlliance) {
    this.pathfinder = Objects.requireNonNull(pathfinder, "pathfinder must not be null");
    this.polylineFollower =
        Objects.requireNonNull(polylineFollower, "polylineFollower must not be null");
    this.closeInAligner = Objects.requireNonNull(closeInAligner, "closeInAligner must not be null");
    this.cbfFilter = Objects.requireNonNull(cbfFilter, "cbfFilter must not be null");
    this.allianceFlipper =
        Objects.requireNonNull(allianceFlipper, "allianceFlipper must not be null");
    this.shouldFlipAlliance =
        Objects.requireNonNull(shouldFlipAlliance, "shouldFlipAlliance must not be null");
  }

  /**
   * Configures YAMS-style NT4 telemetry publishing (and live tuning at {@link
   * TelemetryVerbosity#HIGH}). Call {@link #updateTelemetry()} once per loop in {@code periodic()}
   * (Commands v2) or {@code robotPeriodic()} (Commands v3).
   */
  public MotionController withTelemetry(String tableName, TelemetryVerbosity verbosity) {
    return withTelemetry(tableName, verbosity, null);
  }

  /**
   * Configures YAMS-style NT4 + WPILib {@link DataLog} telemetry publishing (and live tuning at
   * {@link TelemetryVerbosity#HIGH}).
   */
  public MotionController withTelemetry(
      String tableName, TelemetryVerbosity verbosity, DataLog dataLog) {
    if (this.telemetry != null) {
      this.telemetry.close();
    }
    this.telemetry = new PathingTelemetry(tableName, verbosity, dataLog);
    this.telemetry.seedTuningEntries(activeConstraints);
    return this;
  }

  public Optional<PathingTelemetry> getTelemetry() {
    return Optional.ofNullable(telemetry);
  }

  /**
   * Publishes telemetry to NT4 / {@code DataLog} and applies live-tuned {@link MotionConstraints}
   * when verbosity is {@link TelemetryVerbosity#HIGH}.
   */
  public void updateTelemetry() {
    if (telemetry == null) {
      return;
    }
    activeConstraints = telemetry.pollLiveTunedConstraints(activeConstraints);
    double distToGoal = lastCurrentPose.getTranslation().getDistance(activeGoal.getTranslation());
    telemetry.publishSnapshot(
        state,
        lastCurrentPose,
        activeGoal,
        lastCommandedVelocities,
        distToGoal,
        getLastCrossTrackErrorMeters(),
        0,
        0.0);
  }

  public void warmup() {
    pathfinder.warmup();
  }

  public void setRotationOverride(Supplier<OptionalDouble> rotationOverrideRadPerSec) {
    this.rotationOverride =
        rotationOverrideRadPerSec != null ? rotationOverrideRadPerSec : OptionalDouble::empty;
  }

  public void clearRotationOverride() {
    this.rotationOverride = OptionalDouble::empty;
  }

  public void setDynamicObstacles(List<CircularObstacle> obstacles) {
    this.dynamicObstacles = obstacles != null ? List.copyOf(obstacles) : List.of();
  }

  /**
   * Plans a path and starts following it.
   *
   * @param currentPose robot pose on the field
   * @param currentFieldSpeeds measured field-relative velocities
   * @param blueAllianceGoal goal for the Blue alliance, flipped when the robot is on Red
   * @param constraints motion limits and tolerances
   */
  public MotionState startPathfindToPose(
      Pose2d currentPose,
      ChassisVelocities currentFieldSpeeds,
      Pose2d blueAllianceGoal,
      MotionConstraints constraints) {
    Objects.requireNonNull(currentPose, "currentPose must not be null");
    Objects.requireNonNull(currentFieldSpeeds, "currentFieldSpeeds must not be null");
    Objects.requireNonNull(blueAllianceGoal, "blueAllianceGoal must not be null");
    Objects.requireNonNull(constraints, "constraints must not be null");
    Pose2d resolvedGoal =
        shouldFlipAlliance.getAsBoolean()
            ? allianceFlipper.flip(blueAllianceGoal)
            : blueAllianceGoal;
    return startPathfindToFieldPose(currentPose, currentFieldSpeeds, resolvedGoal, constraints);
  }

  /**
   * Plans a path to an exact field-frame pose without alliance flipping and starts following it.
   *
   * <p>Use this for driver-selected or dashboard-selected targets (such as Tap-to-Go) that are
   * already expressed as physical coordinates in the controller's {@link FieldCoordinateSystem}.
   *
   * @param currentPose robot pose on the field
   * @param currentFieldSpeeds measured field-relative velocities
   * @param fieldGoal physical target pose in the controller's field coordinate system
   * @param constraints motion limits and tolerances
   * @return resulting controller state
   */
  public MotionState startPathfindToFieldPose(
      Pose2d currentPose,
      ChassisVelocities currentFieldSpeeds,
      Pose2d fieldGoal,
      MotionConstraints constraints) {
    Objects.requireNonNull(currentPose, "currentPose must not be null");
    Objects.requireNonNull(currentFieldSpeeds, "currentFieldSpeeds must not be null");
    Objects.requireNonNull(fieldGoal, "fieldGoal must not be null");
    this.activeConstraints = Objects.requireNonNull(constraints, "constraints must not be null");
    if (this.telemetry != null) {
      this.activeConstraints = this.telemetry.applyTuningOverrides(activeConstraints);
    }
    this.lastCurrentPose = currentPose;
    this.activeTrajectory = null;
    this.activeGoal = fieldGoal;
    resetTracking(currentPose);

    double directDist = currentPose.getTranslation().getDistance(activeGoal.getTranslation());
    if (directDist <= activeConstraints.terminalHandoffRadiusMeters()) {
      closeInAligner.seedVelocity(currentFieldSpeeds);
      state = MotionState.CLOSE_IN_ALIGN;
      return state;
    }

    Optional<List<Translation2d>> route =
        pathfinder.findPath(currentPose.getTranslation(), activeGoal.getTranslation());
    if (route.isEmpty()) {
      state = MotionState.NO_PATH;
      return state;
    }

    polylineFollower.setPath(route.get(), activeGoal.getRotation(), currentFieldSpeeds);
    state = MotionState.FOLLOWING_POLYLINE;
    return state;
  }

  /**
   * Starts driving straight to a goal without planning around obstacles.
   *
   * @param currentPose robot pose on the field
   * @param blueAllianceGoal goal for the Blue alliance, flipped when the robot is on Red
   * @param constraints motion limits and tolerances
   */
  public MotionState startDriveToPose(
      Pose2d currentPose, Pose2d blueAllianceGoal, MotionConstraints constraints) {
    Objects.requireNonNull(currentPose, "currentPose must not be null");
    Objects.requireNonNull(blueAllianceGoal, "blueAllianceGoal must not be null");
    this.activeConstraints = Objects.requireNonNull(constraints, "constraints must not be null");
    if (this.telemetry != null) {
      this.activeConstraints = this.telemetry.applyTuningOverrides(activeConstraints);
    }
    this.lastCurrentPose = currentPose;
    this.activeTrajectory = null;
    this.activeGoal =
        shouldFlipAlliance.getAsBoolean()
            ? allianceFlipper.flip(blueAllianceGoal)
            : blueAllianceGoal;
    resetTracking(currentPose);
    state = MotionState.CLOSE_IN_ALIGN;
    return state;
  }

  public MotionState startFollowTrajectory(
      Pose2d currentPose, TrajectorySource trajectory, MotionConstraints constraints) {
    Objects.requireNonNull(currentPose, "currentPose must not be null");
    Objects.requireNonNull(trajectory, "trajectory must not be null");
    this.activeConstraints = Objects.requireNonNull(constraints, "constraints must not be null");
    if (this.telemetry != null) {
      this.activeConstraints = this.telemetry.applyTuningOverrides(activeConstraints);
    }
    this.lastCurrentPose = currentPose;
    this.activeTrajectory = trajectory;
    this.trajectoryElapsedSeconds = 0.0;
    this.trajectoryClockRate = 1.0;
    boolean flip = shouldFlipAlliance.getAsBoolean();
    this.activeGoal = trajectory.finalPose(flip).orElse(currentPose);
    resetTracking(currentPose);
    if (trajectory.totalTimeSeconds() <= 0.0) {
      state = MotionState.ARRIVED;
      return state;
    }
    state = MotionState.FOLLOWING_TRAJECTORY;
    return state;
  }

  public void cancel() {
    state = MotionState.IDLE;
    activeTrajectory = null;
    trajectoryElapsedSeconds = 0.0;
    closeInAligner.reset();
    stallTimerSeconds = 0.0;
    lastCommandedVelocities = new ChassisVelocities(0.0, 0.0, 0.0);
  }

  public ChassisVelocities update(Pose2d currentPose, double dtSeconds) {
    Objects.requireNonNull(currentPose, "currentPose must not be null");
    this.lastCurrentPose = currentPose;
    if (!Double.isFinite(dtSeconds) || dtSeconds < 0.0) {
      lastCommandedVelocities = new ChassisVelocities(0.0, 0.0, 0.0);
      return lastCommandedVelocities;
    }

    ChassisVelocities cmd =
        switch (state) {
          case IDLE, ARRIVED, STALLED, NO_PATH -> new ChassisVelocities(0.0, 0.0, 0.0);
          case FOLLOWING_POLYLINE -> {
            double remainingPathDist =
                polylineFollower.getRemainingDistanceMeters(currentPose.getTranslation());
            double headingErrRad =
                Math.abs(activeGoal.getRotation().minus(currentPose.getRotation()).getRadians());
            if (checkStall(remainingPathDist, headingErrRad, dtSeconds)) {
              state = MotionState.STALLED;
              yield new ChassisVelocities(0.0, 0.0, 0.0);
            }
            if (remainingPathDist <= activeConstraints.terminalHandoffRadiusMeters()) {
              closeInAligner.reset();
              closeInAligner.seedVelocity(polylineFollower.getLastCommandedVelocities());
              state = MotionState.CLOSE_IN_ALIGN;
              yield stepCloseIn(currentPose, dtSeconds);
            }
            ChassisVelocities raw =
                polylineFollower.calculate(
                    currentPose, activeConstraints, dtSeconds, rotationOverride);
            yield cbfFilter.filter(
                currentPose.getTranslation(),
                raw,
                dynamicObstacles,
                activeConstraints.maxLinearMps());
          }
          case FOLLOWING_TRAJECTORY -> stepTrajectory(currentPose, dtSeconds);
          case CLOSE_IN_ALIGN -> stepCloseIn(currentPose, dtSeconds);
        };
    lastCommandedVelocities = cmd;
    return cmd;
  }

  public MotionState getState() {
    return state;
  }

  public boolean isFinished() {
    return switch (state) {
      case ARRIVED, STALLED, NO_PATH, IDLE -> true;
      case FOLLOWING_POLYLINE, FOLLOWING_TRAJECTORY, CLOSE_IN_ALIGN -> false;
    };
  }

  public Pose2d getActiveGoal() {
    return activeGoal;
  }

  public MotionConstraints getActiveConstraints() {
    return activeConstraints;
  }

  public double getLastCrossTrackErrorMeters() {
    return polylineFollower.getLastCrossTrackErrorMeters();
  }

  private ChassisVelocities stepTrajectory(Pose2d currentPose, double dtSeconds) {
    if (activeTrajectory == null) {
      state = MotionState.IDLE;
      return new ChassisVelocities(0.0, 0.0, 0.0);
    }
    trajectoryElapsedSeconds += dtSeconds * trajectoryClockRate;
    boolean flip = shouldFlipAlliance.getAsBoolean();
    double totalTime = activeTrajectory.totalTimeSeconds();
    double sampleTime = Math.min(trajectoryElapsedSeconds, totalTime);
    Optional<TrajectorySample> sampleOpt = activeTrajectory.sampleAt(sampleTime, flip);
    if (sampleOpt.isEmpty()) {
      state = MotionState.ARRIVED;
      return new ChassisVelocities(0.0, 0.0, 0.0);
    }

    TrajectorySample s = sampleOpt.get();
    double behindMeters = s.pose().getTranslation().getDistance(currentPose.getTranslation());
    // Slow the clock when the robot falls behind, and stop it at maxLead. Otherwise the target runs
    // ahead, and the robot cuts straight across whatever the trajectory goes around.
    double maxLead =
        Math.max(activeConstraints.terminalHandoffRadiusMeters(), TRAJECTORY_MIN_LEAD_METERS);
    trajectoryClockRate = Math.clamp(2.0 * (1.0 - behindMeters / maxLead), 0.0, 1.0);

    double vx =
        s.fieldVelocities().vx * trajectoryClockRate
            + TRAJECTORY_POS_KP * (s.pose().getX() - currentPose.getX());
    double vy =
        s.fieldVelocities().vy * trajectoryClockRate
            + TRAJECTORY_POS_KP * (s.pose().getY() - currentPose.getY());
    double speed = Math.hypot(vx, vy);
    if (speed > activeConstraints.maxLinearMps() && speed > 1e-6) {
      double scale = activeConstraints.maxLinearMps() / speed;
      vx *= scale;
      vy *= scale;
    }

    double omega;
    OptionalDouble override = rotationOverride.get();
    if (override.isPresent() && Double.isFinite(override.getAsDouble())) {
      omega =
          Math.clamp(
              override.getAsDouble(),
              -activeConstraints.maxAngularRadPerSec(),
              activeConstraints.maxAngularRadPerSec());
    } else {
      double headingErr = s.pose().getRotation().minus(currentPose.getRotation()).getRadians();
      omega =
          Math.clamp(
              s.fieldVelocities().omega * trajectoryClockRate + TRAJECTORY_HEADING_KP * headingErr,
              -activeConstraints.maxAngularRadPerSec(),
              activeConstraints.maxAngularRadPerSec());
    }

    boolean timeUp = trajectoryElapsedSeconds >= totalTime;
    if (timeUp) {
      ChassisVelocities endVelocity = s.fieldVelocities();
      if (Math.hypot(endVelocity.vx, endVelocity.vy) > TRAJECTORY_END_AT_REST_MPS) {
        // A trajectory that ends at speed hands off to whatever runs next.
        state = MotionState.ARRIVED;
        return new ChassisVelocities(0.0, 0.0, 0.0);
      }
      // The trajectory ends at rest, but the robot may still be behind it. Once it is close, line
      // up on the final pose (activeGoal) the same way pathfindToPose ends.
      double handoffRadius =
          Math.max(
              activeConstraints.terminalHandoffRadiusMeters(),
              activeConstraints.positionToleranceMeters());
      if (behindMeters <= handoffRadius) {
        resetTracking(currentPose);
        closeInAligner.seedVelocity(lastCommandedVelocities);
        state = MotionState.CLOSE_IN_ALIGN;
        return stepCloseIn(currentPose, dtSeconds);
      }
    }

    if (timeUp || trajectoryClockRate < TRAJECTORY_WAITING_RATE) {
      // Waiting for the robot: it has to keep getting closer to the target.
      double headingErrRad =
          Math.abs(s.pose().getRotation().minus(currentPose.getRotation()).getRadians());
      if (checkStall(behindMeters, headingErrRad, dtSeconds)) {
        state = MotionState.STALLED;
        return new ChassisVelocities(0.0, 0.0, 0.0);
      }
    } else {
      bestDistanceMeters = Double.POSITIVE_INFINITY;
      stallTimerSeconds = 0.0;
    }

    ChassisVelocities raw = new ChassisVelocities(vx, vy, omega);
    return cbfFilter.filter(
        currentPose.getTranslation(), raw, dynamicObstacles, activeConstraints.maxLinearMps());
  }

  private ChassisVelocities stepCloseIn(Pose2d currentPose, double dtSeconds) {
    double distToGoal = currentPose.getTranslation().getDistance(activeGoal.getTranslation());
    double headingErrRad =
        Math.abs(activeGoal.getRotation().minus(currentPose.getRotation()).getRadians());
    if (checkStall(distToGoal, headingErrRad, dtSeconds)) {
      state = MotionState.STALLED;
      return new ChassisVelocities(0.0, 0.0, 0.0);
    }
    ChassisVelocities raw =
        closeInAligner.calculate(
            currentPose, activeGoal, activeConstraints, dtSeconds, rotationOverride);
    if (closeInAligner.isArrived()) {
      state = MotionState.ARRIVED;
      return new ChassisVelocities(0.0, 0.0, 0.0);
    }
    return cbfFilter.filter(
        currentPose.getTranslation(), raw, dynamicObstacles, activeConstraints.maxLinearMps());
  }

  private boolean checkStall(
      double currentDistance, double currentHeadingErrorRad, double dtSeconds) {
    if (activeConstraints.stallTimeoutSeconds() <= 0.0) {
      return false;
    }
    boolean madeLinearProgress =
        currentDistance + STALL_PROGRESS_EPSILON_METERS < bestDistanceMeters;
    boolean inPosTol = currentDistance <= activeConstraints.positionToleranceMeters();
    boolean inHeadingTol = currentHeadingErrorRad <= activeConstraints.headingToleranceRad();
    boolean madeHeadingProgress =
        inPosTol && (currentHeadingErrorRad + Math.toRadians(1.0) < bestHeadingErrorRad);
    if (madeLinearProgress) {
      bestDistanceMeters = currentDistance;
      stallTimerSeconds = 0.0;
      return false;
    }
    if (madeHeadingProgress) {
      bestHeadingErrorRad = currentHeadingErrorRad;
      stallTimerSeconds = 0.0;
      return false;
    }
    if (inPosTol && inHeadingTol) {
      stallTimerSeconds = 0.0;
      return false;
    }
    stallTimerSeconds += dtSeconds;
    return stallTimerSeconds >= activeConstraints.stallTimeoutSeconds();
  }

  private void resetTracking(Pose2d currentPose) {
    closeInAligner.reset();
    bestDistanceMeters = currentPose.getTranslation().getDistance(activeGoal.getTranslation());
    bestHeadingErrorRad =
        Math.abs(activeGoal.getRotation().minus(currentPose.getRotation()).getRadians());
    stallTimerSeconds = 0.0;
  }
}
