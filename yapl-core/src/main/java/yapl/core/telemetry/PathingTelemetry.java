// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.telemetry;

import java.util.Objects;
import org.wpilib.datalog.DataLog;
import org.wpilib.datalog.DoubleLogEntry;
import org.wpilib.datalog.IntegerLogEntry;
import org.wpilib.datalog.StringLogEntry;
import org.wpilib.datalog.StructLogEntry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.networktables.DoubleEntry;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.IntegerPublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.networktables.StructPublisher;
import yapl.core.MotionConstraints;
import yapl.core.MotionController.MotionState;

/**
 * Publishes YAPL state, poses, commanded velocities, and replan metrics to NT4 for AdvantageScope,
 * with optional WPILib {@link DataLog} logging and {@link TelemetryVerbosity#HIGH} live tuning.
 */
public final class PathingTelemetry implements AutoCloseable {
  private final TelemetryVerbosity verbosity;

  private final StructPublisher<Pose2d> goalPosePub;
  private final StringPublisher statePub;
  private final DoublePublisher distancePub;
  private final DoublePublisher ctePub;

  private final StructPublisher<Pose2d> currentPosePub;
  private final DoublePublisher cmdVxPub;
  private final DoublePublisher cmdVyPub;
  private final DoublePublisher cmdOmegaPub;
  private final IntegerPublisher totalReplansPub;
  private final DoublePublisher replanLatencyUsPub;

  private final DoubleEntry maxLinearMpsEntry;
  private final DoubleEntry maxLinearAccelEntry;
  private final DoubleEntry maxAngularRadPerSecEntry;
  private final DoubleEntry posTolMetersEntry;
  private final DoubleEntry headingTolRadEntry;
  private final DoubleEntry handoffRadiusEntry;
  private final DoubleEntry stallTimeoutEntry;
  private MotionConstraints lastSeededConstraints;
  private MotionConstraints lastRequestedConstraints;

  private final StructLogEntry<Pose2d> goalPoseLog;
  private final StringLogEntry stateLog;
  private final DoubleLogEntry distanceLog;
  private final DoubleLogEntry cteLog;
  private final StructLogEntry<Pose2d> currentPoseLog;
  private final DoubleLogEntry cmdVxLog;
  private final DoubleLogEntry cmdVyLog;
  private final DoubleLogEntry cmdOmegaLog;
  private final IntegerLogEntry totalReplansLog;
  private final DoubleLogEntry replanLatencyUsLog;

  public PathingTelemetry(String tableName) {
    this(tableName, TelemetryVerbosity.LOW, null);
  }

  public PathingTelemetry(String tableName, DataLog dataLog) {
    this(tableName, TelemetryVerbosity.LOW, dataLog);
  }

  public PathingTelemetry(String tableName, TelemetryVerbosity verbosity) {
    this(tableName, verbosity, null);
  }

  public PathingTelemetry(String tableName, TelemetryVerbosity verbosity, DataLog dataLog) {
    Objects.requireNonNull(tableName, "tableName must not be null");
    this.verbosity = Objects.requireNonNull(verbosity, "verbosity must not be null");
    NetworkTable table = NetworkTableInstance.getDefault().getTable(tableName);

    this.goalPosePub = table.getStructTopic("GoalPose", Pose2d.struct).publish();
    this.statePub = table.getStringTopic("State").publish();
    this.distancePub = table.getDoubleTopic("DistanceToGoalMeters").publish();
    this.ctePub = table.getDoubleTopic("CrossTrackErrorMeters").publish();

    boolean midOrHigh = verbosity == TelemetryVerbosity.MID || verbosity == TelemetryVerbosity.HIGH;
    if (midOrHigh) {
      this.currentPosePub = table.getStructTopic("CurrentPose", Pose2d.struct).publish();
      this.cmdVxPub = table.getDoubleTopic("CommandedVxMps").publish();
      this.cmdVyPub = table.getDoubleTopic("CommandedVyMps").publish();
      this.cmdOmegaPub = table.getDoubleTopic("CommandedOmegaRadPerSec").publish();
      this.totalReplansPub = table.getIntegerTopic("TotalReplans").publish();
      this.replanLatencyUsPub = table.getDoubleTopic("AvgReplanMicros").publish();
    } else {
      this.currentPosePub = null;
      this.cmdVxPub = null;
      this.cmdVyPub = null;
      this.cmdOmegaPub = null;
      this.totalReplansPub = null;
      this.replanLatencyUsPub = null;
    }

    if (verbosity == TelemetryVerbosity.HIGH) {
      NetworkTable tuning = table.getSubTable("Tuning");
      MotionConstraints defaults = MotionConstraints.defaultSwerve();
      this.maxLinearMpsEntry =
          tuning.getDoubleTopic("MaxLinearMps").getEntry(defaults.maxLinearMps());
      this.maxLinearAccelEntry =
          tuning.getDoubleTopic("MaxLinearAccelMps2").getEntry(defaults.maxLinearAccelMps2());
      this.maxAngularRadPerSecEntry =
          tuning.getDoubleTopic("MaxAngularRadPerSec").getEntry(defaults.maxAngularRadPerSec());
      this.posTolMetersEntry =
          tuning
              .getDoubleTopic("PositionToleranceMeters")
              .getEntry(defaults.positionToleranceMeters());
      this.headingTolRadEntry =
          tuning.getDoubleTopic("HeadingToleranceRad").getEntry(defaults.headingToleranceRad());
      this.handoffRadiusEntry =
          tuning
              .getDoubleTopic("TerminalHandoffRadiusMeters")
              .getEntry(defaults.terminalHandoffRadiusMeters());
      this.stallTimeoutEntry =
          tuning.getDoubleTopic("StallTimeoutSeconds").getEntry(defaults.stallTimeoutSeconds());
    } else {
      this.maxLinearMpsEntry = null;
      this.maxLinearAccelEntry = null;
      this.maxAngularRadPerSecEntry = null;
      this.posTolMetersEntry = null;
      this.headingTolRadEntry = null;
      this.handoffRadiusEntry = null;
      this.stallTimeoutEntry = null;
    }

    if (dataLog != null) {
      String prefix = tableName.startsWith("/") ? tableName : "/" + tableName;
      this.goalPoseLog = StructLogEntry.create(dataLog, prefix + "/GoalPose", Pose2d.struct);
      this.stateLog = new StringLogEntry(dataLog, prefix + "/State");
      this.distanceLog = new DoubleLogEntry(dataLog, prefix + "/DistanceToGoalMeters");
      this.cteLog = new DoubleLogEntry(dataLog, prefix + "/CrossTrackErrorMeters");
      if (midOrHigh) {
        this.currentPoseLog =
            StructLogEntry.create(dataLog, prefix + "/CurrentPose", Pose2d.struct);
        this.cmdVxLog = new DoubleLogEntry(dataLog, prefix + "/CommandedVxMps");
        this.cmdVyLog = new DoubleLogEntry(dataLog, prefix + "/CommandedVyMps");
        this.cmdOmegaLog = new DoubleLogEntry(dataLog, prefix + "/CommandedOmegaRadPerSec");
        this.totalReplansLog = new IntegerLogEntry(dataLog, prefix + "/TotalReplans");
        this.replanLatencyUsLog = new DoubleLogEntry(dataLog, prefix + "/AvgReplanMicros");
      } else {
        this.currentPoseLog = null;
        this.cmdVxLog = null;
        this.cmdVyLog = null;
        this.cmdOmegaLog = null;
        this.totalReplansLog = null;
        this.replanLatencyUsLog = null;
      }
    } else {
      this.goalPoseLog = null;
      this.stateLog = null;
      this.distanceLog = null;
      this.cteLog = null;
      this.currentPoseLog = null;
      this.cmdVxLog = null;
      this.cmdVyLog = null;
      this.cmdOmegaLog = null;
      this.totalReplansLog = null;
      this.replanLatencyUsLog = null;
    }
  }

  public TelemetryVerbosity getVerbosity() {
    return verbosity;
  }

  /**
   * Returns the constraints a new path should use: {@code requested}, except for any {@code
   * Tuning/} value someone set on NetworkTables to something other than what the previous path
   * asked for, which is kept. Then
   * writes the result back to the {@code Tuning/} entries. Below {@link TelemetryVerbosity#HIGH}
   * this returns {@code requested} unchanged.
   *
   * <p>Without this, starting a path would overwrite a value tuned between runs with the
   * command's own constraints.
   *
   * @param requested the constraints passed to the path command
   * @return the constraints to use for the new path
   */
  public MotionConstraints applyTuningOverrides(MotionConstraints requested) {
    Objects.requireNonNull(requested, "requested must not be null");
    if (verbosity != TelemetryVerbosity.HIGH) {
      return requested;
    }
    // What YAPL would have put in the entries if nobody had tuned them.
    MotionConstraints seeded =
        lastRequestedConstraints != null ? lastRequestedConstraints : lastSeededConstraints;
    lastRequestedConstraints = requested;
    if (seeded == null) {
      seedTuningEntries(requested);
      return requested;
    }
    double maxLin =
        keepTuned(maxLinearMpsEntry, seeded.maxLinearMps(), requested.maxLinearMps(), true);
    double maxAcc =
        keepTuned(
            maxLinearAccelEntry, seeded.maxLinearAccelMps2(), requested.maxLinearAccelMps2(), true);
    double maxAng =
        keepTuned(
            maxAngularRadPerSecEntry,
            seeded.maxAngularRadPerSec(),
            requested.maxAngularRadPerSec(),
            true);
    double posTol =
        keepTuned(
            posTolMetersEntry,
            seeded.positionToleranceMeters(),
            requested.positionToleranceMeters(),
            true);
    double headTol =
        keepTuned(
            headingTolRadEntry,
            seeded.headingToleranceRad(),
            requested.headingToleranceRad(),
            true);
    double handoff =
        keepTuned(
            handoffRadiusEntry,
            seeded.terminalHandoffRadiusMeters(),
            requested.terminalHandoffRadiusMeters(),
            false);
    double stall =
        keepTuned(
            stallTimeoutEntry,
            seeded.stallTimeoutSeconds(),
            requested.stallTimeoutSeconds(),
            false);
    MotionConstraints result =
        new MotionConstraints(
            maxLin,
            maxAcc,
            maxAng,
            requested.maxAngularAccelRadPerSec2(),
            posTol,
            headTol,
            handoff,
            stall);
    seedTuningEntries(result);
    return result;
  }

  /** The entry's value if someone set it to something other than {@code seeded} (and it is valid). */
  private static double keepTuned(
      DoubleEntry entry, double seeded, double requested, boolean mustBePositive) {
    double value = entry.get(seeded);
    boolean changed = Double.compare(value, seeded) != 0;
    boolean valid = mustBePositive ? isPositiveFinite(value) : isNonNegativeFinite(value);
    return changed && valid ? value : requested;
  }

  /** Seeds {@link TelemetryVerbosity#HIGH} NT4 live-tuning entries with the active constraints. */
  public void seedTuningEntries(MotionConstraints constraints) {
    if (verbosity != TelemetryVerbosity.HIGH || constraints == null) {
      return;
    }
    lastSeededConstraints = constraints;
    maxLinearMpsEntry.set(constraints.maxLinearMps());
    maxLinearAccelEntry.set(constraints.maxLinearAccelMps2());
    maxAngularRadPerSecEntry.set(constraints.maxAngularRadPerSec());
    posTolMetersEntry.set(constraints.positionToleranceMeters());
    headingTolRadEntry.set(constraints.headingToleranceRad());
    handoffRadiusEntry.set(constraints.terminalHandoffRadiusMeters());
    stallTimeoutEntry.set(constraints.stallTimeoutSeconds());
  }

  /**
   * Reads live-tuned {@link MotionConstraints} from NT4 when verbosity is {@link
   * TelemetryVerbosity#HIGH}. Returns {@code current} unchanged if values are unmodified or invalid
   * or when verbosity is below {@code HIGH}.
   */
  public MotionConstraints pollLiveTunedConstraints(MotionConstraints current) {
    Objects.requireNonNull(current, "current must not be null");
    if (verbosity != TelemetryVerbosity.HIGH) {
      return current;
    }
    double maxLin = maxLinearMpsEntry.get(current.maxLinearMps());
    double maxAcc = maxLinearAccelEntry.get(current.maxLinearAccelMps2());
    double maxAng = maxAngularRadPerSecEntry.get(current.maxAngularRadPerSec());
    double posTol = posTolMetersEntry.get(current.positionToleranceMeters());
    double headTol = headingTolRadEntry.get(current.headingToleranceRad());
    double handoff = handoffRadiusEntry.get(current.terminalHandoffRadiusMeters());
    double stall = stallTimeoutEntry.get(current.stallTimeoutSeconds());

    boolean unchanged =
        Double.compare(maxLin, current.maxLinearMps()) == 0
            && Double.compare(maxAcc, current.maxLinearAccelMps2()) == 0
            && Double.compare(maxAng, current.maxAngularRadPerSec()) == 0
            && Double.compare(posTol, current.positionToleranceMeters()) == 0
            && Double.compare(headTol, current.headingToleranceRad()) == 0
            && Double.compare(handoff, current.terminalHandoffRadiusMeters()) == 0
            && Double.compare(stall, current.stallTimeoutSeconds()) == 0;
    if (unchanged) {
      return current;
    }
    if (!isPositiveFinite(maxLin)
        || !isPositiveFinite(maxAcc)
        || !isPositiveFinite(maxAng)
        || !isPositiveFinite(posTol)
        || !isPositiveFinite(headTol)
        || !isNonNegativeFinite(handoff)
        || !isNonNegativeFinite(stall)) {
      return current;
    }
    return new MotionConstraints(
        maxLin,
        maxAcc,
        maxAng,
        current.maxAngularAccelRadPerSec2(),
        posTol,
        headTol,
        handoff,
        stall);
  }

  public void publish(
      MotionState state, Pose2d goalPose, double distanceMeters, double crossTrackErrorMeters) {
    publishSnapshot(state, null, goalPose, null, distanceMeters, crossTrackErrorMeters, 0, 0.0);
  }

  public void publishSnapshot(
      MotionState state,
      Pose2d currentPose,
      Pose2d goalPose,
      ChassisVelocities commandedVelocities,
      double distanceMeters,
      double crossTrackErrorMeters,
      int totalReplans,
      double avgReplanMicros) {
    Objects.requireNonNull(state, "state must not be null");
    String stateName = state.name();
    statePub.set(stateName);
    if (goalPose != null) {
      goalPosePub.set(goalPose);
    }
    distancePub.set(distanceMeters);
    ctePub.set(crossTrackErrorMeters);

    if (currentPosePub != null) {
      if (currentPose != null) {
        currentPosePub.set(currentPose);
      }
      if (commandedVelocities != null) {
        cmdVxPub.set(commandedVelocities.vx);
        cmdVyPub.set(commandedVelocities.vy);
        cmdOmegaPub.set(commandedVelocities.omega);
      }
      totalReplansPub.set(totalReplans);
      replanLatencyUsPub.set(avgReplanMicros);
    }

    if (stateLog != null) {
      stateLog.append(stateName);
      if (goalPose != null) {
        goalPoseLog.append(goalPose);
      }
      distanceLog.append(distanceMeters);
      cteLog.append(crossTrackErrorMeters);
      if (currentPoseLog != null) {
        if (currentPose != null) {
          currentPoseLog.append(currentPose);
        }
        if (commandedVelocities != null) {
          cmdVxLog.append(commandedVelocities.vx);
          cmdVyLog.append(commandedVelocities.vy);
          cmdOmegaLog.append(commandedVelocities.omega);
        }
        totalReplansLog.append(totalReplans);
        replanLatencyUsLog.append(avgReplanMicros);
      }
    }
  }

  @Override
  public void close() {
    goalPosePub.close();
    statePub.close();
    distancePub.close();
    ctePub.close();
    if (currentPosePub != null) {
      currentPosePub.close();
      cmdVxPub.close();
      cmdVyPub.close();
      cmdOmegaPub.close();
      totalReplansPub.close();
      replanLatencyUsPub.close();
    }
    if (maxLinearMpsEntry != null) {
      maxLinearMpsEntry.close();
      maxLinearAccelEntry.close();
      maxAngularRadPerSecEntry.close();
      posTolMetersEntry.close();
      headingTolRadEntry.close();
      handoffRadiusEntry.close();
      stallTimeoutEntry.close();
    }
  }

  private static boolean isPositiveFinite(double value) {
    return Double.isFinite(value) && value > 0.0;
  }

  private static boolean isNonNegativeFinite(double value) {
    return Double.isFinite(value) && value >= 0.0;
  }
}
