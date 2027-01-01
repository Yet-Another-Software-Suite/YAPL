// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.telemetry;

import java.util.Objects;
import java.util.Optional;
import java.util.function.Consumer;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.DoubleSubscriber;
import org.wpilib.networktables.IntegerPublisher;
import org.wpilib.networktables.IntegerSubscriber;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import yapl.core.DriveInterface;
import yapl.core.FieldCoordinateSystem;
import yapl.core.MotionConstraints;
import yapl.core.MotionController;
import yapl.core.nav.NavGrid;

/**
 * Robot-side NT4 subscriber for Driver Station Tap-to-Go field targets under {@code
 * /YAPL/TouchGoal/*}.
 *
 * <p>Subscribed keys:
 *
 * <ul>
 *   <li>{@code x} (double): target field X in meters
 *   <li>{@code y} (double): target field Y in meters
 *   <li>{@code headingDeg} (double): target field heading in degrees
 *   <li>{@code seqNum} (int): strictly increasing monotonic counter bumped on each Send press
 *   <li>{@code cancelSeq} (int): strictly increasing monotonic counter bumped on each Cancel press
 * </ul>
 *
 * <p>Call {@link #poll()} once per robot loop (for example in {@code teleopPeriodic()} or {@code
 * robotPeriodic()}). A goal callback fires only when {@code seqNum} strictly increases above the
 * last seen counter and {@code (x, y)} lies inside the configured field bounds. If {@code
 * cancelSeq} strictly increases (including on the same loop as {@code seqNum}), cancel always takes
 * priority.
 */
public final class TouchGoalSubscriber implements AutoCloseable {
  /** Default NT4 subtable path ({@code /YAPL/TouchGoal}). */
  public static final String DEFAULT_TABLE_PATH = "YAPL/TouchGoal";

  /** Default welded 2026/2027 FRC field length in meters. */
  public static final double DEFAULT_FIELD_LENGTH_METERS = 16.541;

  /** Default welded 2026/2027 FRC field width in meters. */
  public static final double DEFAULT_FIELD_WIDTH_METERS = 8.069;

  public static final String KEY_X = "x";
  public static final String KEY_Y = "y";
  public static final String KEY_HEADING_DEG = "headingDeg";
  public static final String KEY_SEQ_NUM = "seqNum";
  public static final String KEY_CANCEL_SEQ = "cancelSeq";
  public static final String KEY_ACK_SEQ = "ackSeq";
  public static final String KEY_ACK_CANCEL_SEQ = "ackCancelSeq";
  public static final String KEY_STATUS = "status";
  public static final String KEY_COORDINATE_SYSTEM = "coordinateSystem";

  /** Outcome of a single {@link #poll()} evaluation. */
  public enum PollStatus {
    NO_CHANGE,
    GOAL_ACCEPTED,
    REJECTED_OUT_OF_BOUNDS,
    REJECTED_NON_FINITE,
    CANCELED
  }

  private final DoubleSubscriber xSub;
  private final DoubleSubscriber ySub;
  private final DoubleSubscriber headingDegSub;
  private final IntegerSubscriber seqNumSub;
  private final IntegerSubscriber cancelSeqSub;
  private final IntegerPublisher ackSeqPub;
  private final IntegerPublisher ackCancelSeqPub;
  private final StringPublisher statusPub;
  private final StringPublisher coordinateSystemPub;

  private final double fieldLengthMeters;
  private final double fieldWidthMeters;
  private final FieldCoordinateSystem coordinateSystem;
  private final double boundaryMarginMeters;
  private final Consumer<Pose2d> onGoal;
  private final Runnable onCancel;

  private long lastSeqNum = 0L;
  private long lastCancelSeq = 0L;
  private Pose2d lastAcceptedGoal = null;
  private PollStatus lastStatus = PollStatus.NO_CHANGE;

  /**
   * Creates a subscriber on the default NT4 table {@code /YAPL/TouchGoal} using the default welded
   * field ({@code 16.541 m x 8.069 m}) in {@link FieldCoordinateSystem#CENTER_RED}.
   */
  public TouchGoalSubscriber(Consumer<Pose2d> onGoal, Runnable onCancel) {
    this(
        NetworkTableInstance.getDefault().getTable(DEFAULT_TABLE_PATH),
        DEFAULT_FIELD_LENGTH_METERS,
        DEFAULT_FIELD_WIDTH_METERS,
        FieldCoordinateSystem.CENTER_RED,
        0.0,
        onGoal,
        onCancel);
  }

  /**
   * Creates a subscriber on the default NT4 table {@code /YAPL/TouchGoal} using field dimensions and
   * coordinate system from {@code navGrid}.
   */
  public TouchGoalSubscriber(NavGrid navGrid, Consumer<Pose2d> onGoal, Runnable onCancel) {
    this(
        NetworkTableInstance.getDefault().getTable(DEFAULT_TABLE_PATH),
        Objects.requireNonNull(navGrid, "navGrid must not be null").getFieldLengthMeters(),
        navGrid.getFieldWidthMeters(),
        navGrid.getCoordinateSystem(),
        0.0,
        onGoal,
        onCancel);
  }

  /**
   * Creates a subscriber on the default NT4 table {@code /YAPL/TouchGoal} with explicit field
   * bounds and coordinate system.
   */
  public TouchGoalSubscriber(
      double fieldLengthMeters,
      double fieldWidthMeters,
      FieldCoordinateSystem coordinateSystem,
      Consumer<Pose2d> onGoal,
      Runnable onCancel) {
    this(
        NetworkTableInstance.getDefault().getTable(DEFAULT_TABLE_PATH),
        fieldLengthMeters,
        fieldWidthMeters,
        coordinateSystem,
        0.0,
        onGoal,
        onCancel);
  }

  /**
   * Creates a subscriber on an explicit {@link NetworkTable} with full bounds and wall margin
   * configuration.
   *
   * @param table NT4 table hosting {@code x}, {@code y}, {@code headingDeg}, {@code seqNum}, and
   *     {@code cancelSeq}
   * @param fieldLengthMeters field X span in meters (&gt; 0)
   * @param fieldWidthMeters field Y span in meters (&gt; 0)
   * @param coordinateSystem coordinate frame of incoming poses ({@code CENTER_RED} or {@code
   *     BLUE_WALL})
   * @param boundaryMarginMeters inward wall inset margin in meters (&gt;= 0)
   * @param onGoal callback invoked with the validated physical field pose when {@code seqNum}
   *     strictly increases
   * @param onCancel callback invoked when {@code cancelSeq} strictly increases
   */
  public TouchGoalSubscriber(
      NetworkTable table,
      double fieldLengthMeters,
      double fieldWidthMeters,
      FieldCoordinateSystem coordinateSystem,
      double boundaryMarginMeters,
      Consumer<Pose2d> onGoal,
      Runnable onCancel) {
    Objects.requireNonNull(table, "table must not be null");
    if (!Double.isFinite(fieldLengthMeters) || fieldLengthMeters <= 0.0) {
      throw new IllegalArgumentException("fieldLengthMeters must be positive and finite");
    }
    if (!Double.isFinite(fieldWidthMeters) || fieldWidthMeters <= 0.0) {
      throw new IllegalArgumentException("fieldWidthMeters must be positive and finite");
    }
    this.coordinateSystem =
        Objects.requireNonNull(coordinateSystem, "coordinateSystem must not be null");
    if (!Double.isFinite(boundaryMarginMeters) || boundaryMarginMeters < 0.0) {
      throw new IllegalArgumentException("boundaryMarginMeters must be finite and >= 0");
    }
    if (2.0 * boundaryMarginMeters > Math.min(fieldLengthMeters, fieldWidthMeters)) {
      throw new IllegalArgumentException(
          "boundaryMarginMeters leaves no valid interior inside the field");
    }
    this.fieldLengthMeters = fieldLengthMeters;
    this.fieldWidthMeters = fieldWidthMeters;
    this.boundaryMarginMeters = boundaryMarginMeters;
    this.onGoal = Objects.requireNonNull(onGoal, "onGoal must not be null");
    this.onCancel = Objects.requireNonNull(onCancel, "onCancel must not be null");

    this.xSub = table.getDoubleTopic(KEY_X).subscribe(Double.NaN);
    this.ySub = table.getDoubleTopic(KEY_Y).subscribe(Double.NaN);
    this.headingDegSub = table.getDoubleTopic(KEY_HEADING_DEG).subscribe(0.0);
    this.seqNumSub = table.getIntegerTopic(KEY_SEQ_NUM).subscribe(0L);
    this.cancelSeqSub = table.getIntegerTopic(KEY_CANCEL_SEQ).subscribe(0L);

    this.ackSeqPub = table.getIntegerTopic(KEY_ACK_SEQ).publish();
    this.ackCancelSeqPub = table.getIntegerTopic(KEY_ACK_CANCEL_SEQ).publish();
    this.statusPub = table.getStringTopic(KEY_STATUS).publish();
    this.coordinateSystemPub = table.getStringTopic(KEY_COORDINATE_SYSTEM).publish();

    // Adopt any retained or pre-existing NT4 sequence counters on startup so a stale goal or
    // cancel from an earlier session never fires on boot before a fresh driver action.
    syncToCurrentSequences();
    this.statusPub.set("IDLE");
    this.coordinateSystemPub.set(coordinateSystem.name());
  }

  /**
   * Creates a subscriber wired directly to {@link MotionController#startPathfindToFieldPose} and
   * {@link MotionController#cancel()} on the default welded field ({@code CENTER_RED}).
   */
  public static TouchGoalSubscriber forMotionController(
      MotionController controller, DriveInterface drive, MotionConstraints constraints) {
    return forMotionController(
        NetworkTableInstance.getDefault().getTable(DEFAULT_TABLE_PATH),
        controller,
        drive,
        constraints,
        DEFAULT_FIELD_LENGTH_METERS,
        DEFAULT_FIELD_WIDTH_METERS,
        FieldCoordinateSystem.CENTER_RED,
        0.0);
  }

  /**
   * Creates a subscriber wired directly to {@link MotionController#startPathfindToFieldPose} and
   * {@link MotionController#cancel()} using the dimensions and coordinate system of {@code
   * navGrid}.
   */
  public static TouchGoalSubscriber forMotionController(
      MotionController controller,
      DriveInterface drive,
      MotionConstraints constraints,
      NavGrid navGrid) {
    Objects.requireNonNull(navGrid, "navGrid must not be null");
    return forMotionController(
        NetworkTableInstance.getDefault().getTable(DEFAULT_TABLE_PATH),
        controller,
        drive,
        constraints,
        navGrid.getFieldLengthMeters(),
        navGrid.getFieldWidthMeters(),
        navGrid.getCoordinateSystem(),
        0.0);
  }

  /**
   * Creates a subscriber on an explicit {@link NetworkTable} wired directly to {@link
   * MotionController#startPathfindToFieldPose} and {@link MotionController#cancel()}.
   */
  public static TouchGoalSubscriber forMotionController(
      NetworkTable table,
      MotionController controller,
      DriveInterface drive,
      MotionConstraints constraints,
      double fieldLengthMeters,
      double fieldWidthMeters,
      FieldCoordinateSystem coordinateSystem,
      double boundaryMarginMeters) {
    Objects.requireNonNull(controller, "controller must not be null");
    Objects.requireNonNull(drive, "drive must not be null");
    Objects.requireNonNull(constraints, "constraints must not be null");
    return new TouchGoalSubscriber(
        table,
        fieldLengthMeters,
        fieldWidthMeters,
        coordinateSystem,
        boundaryMarginMeters,
        fieldGoal ->
            controller.startPathfindToFieldPose(
                drive.poseSupplier().get(),
                drive.fieldSpeedsSupplier().get(),
                fieldGoal,
                constraints),
        () -> {
          controller.cancel();
          drive.stop();
        });
  }

  /**
   * Advances tracked sequence baselines to the current NT4 values without invoking callbacks and
   * publishes the synced baselines to {@code ackSeq} and {@code ackCancelSeq}.
   *
   * <p>Called automatically during construction so retained NT4 values never trigger on robot boot.
   * Call again in {@code teleopInit()} if taps received while disabled should be ignored.
   */
  public void syncToCurrentSequences() {
    lastSeqNum = Math.max(lastSeqNum, seqNumSub.get(0L));
    lastCancelSeq = Math.max(lastCancelSeq, cancelSeqSub.get(0L));
    ackSeqPub.set(lastSeqNum);
    ackCancelSeqPub.set(lastCancelSeq);
  }

  /**
   * Polls NT4 for a new Tap-to-Go goal or cancel request.
   *
   * <p>Cancel always takes precedence over a goal received in the same tick. Goals are accepted
   * only when {@code seqNum} strictly exceeds the previously observed counter and the target pose
   * is finite and within field bounds.
   *
   * @return status describing the action taken on this poll
   */
  public PollStatus poll() {
    long cancelSeq = cancelSeqSub.get(0L);
    long seqNum = seqNumSub.get(0L);

    if (cancelSeq > lastCancelSeq) {
      lastCancelSeq = cancelSeq;
      if (seqNum > lastSeqNum) {
        lastSeqNum = seqNum;
      }
      lastStatus = PollStatus.CANCELED;
      ackCancelSeqPub.set(cancelSeq);
      statusPub.set(lastStatus.name());
      onCancel.run();
      return lastStatus;
    }

    if (seqNum <= lastSeqNum) {
      lastStatus = PollStatus.NO_CHANGE;
      return lastStatus;
    }

    // Consume the monotonic sequence counter immediately so rejected goals are never re-evaluated
    // until the dashboard increments seqNum again.
    lastSeqNum = seqNum;

    double x = xSub.get(Double.NaN);
    double y = ySub.get(Double.NaN);
    double headingDeg = headingDegSub.get(0.0);

    if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(headingDeg)) {
      lastStatus = PollStatus.REJECTED_NON_FINITE;
      statusPub.set(lastStatus.name());
      return lastStatus;
    }

    if (!isWithinFieldBounds(x, y)) {
      lastStatus = PollStatus.REJECTED_OUT_OF_BOUNDS;
      statusPub.set(lastStatus.name());
      return lastStatus;
    }

    Pose2d goal = new Pose2d(x, y, Rotation2d.fromDegrees(headingDeg));
    lastAcceptedGoal = goal;
    lastStatus = PollStatus.GOAL_ACCEPTED;
    ackSeqPub.set(seqNum);
    statusPub.set(lastStatus.name());
    onGoal.accept(goal);
    return lastStatus;
  }

  /** Returns {@code true} if {@code (xMeters, yMeters)} lies within the allowed field bounds. */
  public boolean isWithinFieldBounds(double xMeters, double yMeters) {
    return coordinateSystem.isWithinBounds(
        xMeters, yMeters, fieldLengthMeters, fieldWidthMeters, boundaryMarginMeters);
  }

  public long getLastSeqNum() {
    return lastSeqNum;
  }

  public long getLastCancelSeq() {
    return lastCancelSeq;
  }

  public Optional<Pose2d> getLastAcceptedGoal() {
    return Optional.ofNullable(lastAcceptedGoal);
  }

  public PollStatus getLastStatus() {
    return lastStatus;
  }

  public double getFieldLengthMeters() {
    return fieldLengthMeters;
  }

  public double getFieldWidthMeters() {
    return fieldWidthMeters;
  }

  public FieldCoordinateSystem getCoordinateSystem() {
    return coordinateSystem;
  }

  public double getBoundaryMarginMeters() {
    return boundaryMarginMeters;
  }

  @Override
  public void close() {
    xSub.close();
    ySub.close();
    headingDegSub.close();
    seqNumSub.close();
    cancelSeqSub.close();
    ackSeqPub.close();
    ackCancelSeqPub.close();
    statusPub.close();
    coordinateSystemPub.close();
  }
}
