// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.verify;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Objects;
import java.util.concurrent.locks.ReentrantLock;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.RobotController;
import yapl.core.DriveInterface;
import yapl.core.MotionController;
import yapl.core.MotionController.MotionState;

/**
 * Runs real YAPL Commands v3 commands without a robot, a simulation GUI or an enabled Driver
 * Station.
 *
 * <p>Each harness has its own {@link Scheduler#createIndependentScheduler() independent scheduler},
 * drive mechanism, simulated drivetrain and virtual clock. Every {@link #step()} runs the scheduler
 * once, moves the drivetrain by one period, and then advances the clock by exactly that period. The
 * same inputs therefore always give the same {@link #trace()}.
 *
 * <p>YAPL commands read time from {@link RobotController#getTime()}, which has one time source per
 * program. The harness replaces that source only while one of its own methods is calling the
 * scheduler, and only for the calling thread. It then puts back WPILib's default source. Do not use
 * the harness in a program that sets its own source with {@code RobotController.setTimeSource(...)},
 * because that source would be lost.
 *
 * <p>The drivetrain follows each commanded field-relative velocity with a first-order lag. It has no
 * wheel slip, and it does not collide with anything.
 *
 * <p>Commands v3 coroutines need the JVM argument {@code
 * --add-opens=java.base/jdk.internal.vm=ALL-UNNAMED}. A harness must be used from one thread.
 */
public final class YaplHeadlessCommandHarness {
  /** Default loop period in seconds. */
  public static final double DEFAULT_PERIOD_SECONDS = 0.02;

  // YAPL commands clamp their time step to this range. Outside it, the controller and the
  // drivetrain would disagree about how much time has passed.
  private static final double MIN_PERIOD_SECONDS = 1e-3;
  private static final double MAX_PERIOD_SECONDS = 0.1;

  private static final ReentrantLock CLOCK_LOCK = new ReentrantLock();

  /** Harness whose clock is in use. Guarded by {@link #CLOCK_LOCK}. */
  private static YaplHeadlessCommandHarness active;

  private final MotionController controller;
  private final long periodNanos;
  private final double periodSeconds;
  private final double lagSeconds;
  private final Scheduler scheduler = Scheduler.createIndependentScheduler();
  private final Mechanism mechanism = new HeadlessDrive();
  private final DriveInterface drive =
      new DriveInterface(this::pose, this::velocity, this::acceptCommand);
  private final List<Sample> trace = new ArrayList<>();

  private long clockNanos;
  private Pose2d pose;
  private double vx;
  private double vy;
  private double omega;
  private double commandedVx;
  private double commandedVy;
  private double commandedOmega;

  /**
   * One loop of a run.
   *
   * @param timeSeconds virtual time at which the scheduler ran
   * @param pose robot pose the commands saw in this loop
   * @param velocity field-relative robot velocity the commands saw in this loop
   * @param commanded field-relative velocity commanded at the end of this loop
   * @param state controller state at the end of this loop
   */
  public record Sample(
      double timeSeconds,
      Pose2d pose,
      ChassisVelocities velocity,
      ChassisVelocities commanded,
      MotionState state) {
    /** Returns the linear speed of the robot in m/s. */
    public double speedMps() {
      return Math.hypot(velocity.vx, velocity.vy);
    }

    /** Returns the commanded linear speed in m/s. */
    public double commandedSpeedMps() {
      return Math.hypot(commanded.vx, commanded.vy);
    }
  }

  /**
   * Creates a harness with a period of {@link #DEFAULT_PERIOD_SECONDS} and a drivetrain that reaches
   * each commanded velocity at once.
   *
   * @param controller controller the commands under test use
   * @param startPose pose of the robot at time zero, at rest
   */
  public YaplHeadlessCommandHarness(MotionController controller, Pose2d startPose) {
    this(controller, startPose, DEFAULT_PERIOD_SECONDS, 0.0);
  }

  /**
   * Creates a harness.
   *
   * @param controller controller the commands under test use
   * @param startPose pose of the robot at time zero, at rest
   * @param periodSeconds loop period in seconds, from {@code 0.001} to {@code 0.1}
   * @param lagSeconds time constant of the drivetrain's first-order lag in seconds, or {@code 0} for
   *     none
   */
  public YaplHeadlessCommandHarness(
      MotionController controller, Pose2d startPose, double periodSeconds, double lagSeconds) {
    this.controller = Objects.requireNonNull(controller, "controller must not be null");
    this.pose = Objects.requireNonNull(startPose, "startPose must not be null");
    if (!(periodSeconds >= MIN_PERIOD_SECONDS && periodSeconds <= MAX_PERIOD_SECONDS)) {
      throw new IllegalArgumentException(
          "periodSeconds must be from 0.001 to 0.1, got " + periodSeconds);
    }
    if (!Double.isFinite(lagSeconds) || lagSeconds < 0.0) {
      throw new IllegalArgumentException("lagSeconds must be finite and >= 0, got " + lagSeconds);
    }
    this.periodNanos = Math.round(periodSeconds * 1e9);
    this.periodSeconds = periodNanos * 1e-9;
    this.lagSeconds = lagSeconds;
  }

  /** Returns the independent scheduler of this harness. */
  public Scheduler scheduler() {
    return scheduler;
  }

  /** Returns the drive mechanism to pass to {@code PathingCommands}. It also runs when disabled. */
  public Mechanism mechanism() {
    return mechanism;
  }

  /** Returns the simulated drivetrain to pass to {@code PathingCommands}. */
  public DriveInterface drive() {
    return drive;
  }

  /** Returns the current robot pose. */
  public Pose2d pose() {
    return pose;
  }

  /** Returns a copy of the current field-relative robot velocity. */
  public ChassisVelocities velocity() {
    return new ChassisVelocities(vx, vy, omega);
  }

  /** Returns a copy of the last commanded field-relative velocity. */
  public ChassisVelocities commandedVelocity() {
    return new ChassisVelocities(commandedVx, commandedVy, commandedOmega);
  }

  /** Returns the virtual time in seconds since the harness was created. */
  public double timeSeconds() {
    return clockNanos * 1e-9;
  }

  /** Returns a read-only view of every loop so far, oldest first. */
  public List<Sample> trace() {
    return Collections.unmodifiableList(trace);
  }

  /**
   * Schedules a command. It starts in the next {@link #step()}.
   *
   * @param command command to run
   * @throws IllegalStateException if the scheduler refuses the command
   */
  public void schedule(Command command) {
    Objects.requireNonNull(command, "command must not be null");
    withVirtualClock(
        () -> {
          Scheduler.ScheduleResult result = scheduler.schedule(command);
          if (!result.successful()) {
            throw new IllegalStateException(
                "Scheduler refused '" + command.name() + "': " + result);
          }
        });
  }

  /**
   * Cancels a command, which runs its {@code whenCanceled} callback.
   *
   * @param command command to cancel
   */
  public void cancel(Command command) {
    Objects.requireNonNull(command, "command must not be null");
    withVirtualClock(() -> scheduler.cancel(command));
  }

  /**
   * Runs one loop: the scheduler, then the drivetrain, then the clock.
   *
   * @return what happened in this loop
   * @throws IllegalStateException if a command sends a velocity that is not finite
   */
  public Sample step() {
    double time = timeSeconds();
    Pose2d poseBefore = pose;
    ChassisVelocities velocityBefore = velocity();
    withVirtualClock(scheduler::run);
    Sample sample =
        new Sample(time, poseBefore, velocityBefore, commandedVelocity(), controller.getState());
    trace.add(sample);
    moveDrivetrain();
    clockNanos += periodNanos;
    return sample;
  }

  /**
   * Runs a number of loops.
   *
   * @param steps number of loops, zero or more
   */
  public void step(int steps) {
    if (steps < 0) {
      throw new IllegalArgumentException("steps must be >= 0, got " + steps);
    }
    for (int i = 0; i < steps; i++) {
      step();
    }
  }

  /**
   * Runs loops until {@code command} is no longer scheduled or running.
   *
   * @param command command to wait for
   * @param timeoutSeconds longest virtual time to wait in seconds (finite and not negative)
   * @return {@code true} if the command ended, {@code false} if the time ran out first
   */
  public boolean runUntilDone(Command command, double timeoutSeconds) {
    Objects.requireNonNull(command, "command must not be null");
    if (!Double.isFinite(timeoutSeconds) || timeoutSeconds < 0.0) {
      throw new IllegalArgumentException(
          "timeoutSeconds must be finite and >= 0, got " + timeoutSeconds);
    }
    double deadline = timeSeconds() + timeoutSeconds;
    while (scheduler.isScheduledOrRunning(command)) {
      if (timeSeconds() >= deadline) {
        return false;
      }
      step();
    }
    return true;
  }

  private void acceptCommand(ChassisVelocities command) {
    Objects.requireNonNull(command, "commanded velocity must not be null");
    if (!Double.isFinite(command.vx)
        || !Double.isFinite(command.vy)
        || !Double.isFinite(command.omega)) {
      throw new IllegalStateException(
          "Non-finite velocity commanded at t=" + timeSeconds() + " s: " + command);
    }
    commandedVx = command.vx;
    commandedVy = command.vy;
    commandedOmega = command.omega;
  }

  /** Moves the drivetrain by one period, using the exact solution of the first-order lag. */
  private void moveDrivetrain() {
    double remaining = lagSeconds > 0.0 ? Math.exp(-periodSeconds / lagSeconds) : 0.0;
    double lagTime = lagSeconds * (1.0 - remaining);
    double dx = commandedVx * periodSeconds + (vx - commandedVx) * lagTime;
    double dy = commandedVy * periodSeconds + (vy - commandedVy) * lagTime;
    double dTheta = commandedOmega * periodSeconds + (omega - commandedOmega) * lagTime;
    pose =
        new Pose2d(
            pose.getX() + dx, pose.getY() + dy, pose.getRotation().plus(new Rotation2d(dTheta)));
    vx = commandedVx + (vx - commandedVx) * remaining;
    vy = commandedVy + (vy - commandedVy) * remaining;
    omega = commandedOmega + (omega - commandedOmega) * remaining;
  }

  private void withVirtualClock(Runnable body) {
    CLOCK_LOCK.lock();
    try {
      YaplHeadlessCommandHarness outer = active;
      active = this;
      if (outer == null) {
        RobotController.setTimeSource(YaplHeadlessCommandHarness::currentNanos);
      }
      try {
        body.run();
      } finally {
        active = outer;
        if (outer == null) {
          RobotController.setTimeSource(RobotController::getMonotonicTime);
        }
      }
    } finally {
      CLOCK_LOCK.unlock();
    }
  }

  /** Returns virtual time on the thread that runs a harness, and normal time on all others. */
  private static long currentNanos() {
    return CLOCK_LOCK.isHeldByCurrentThread() && active != null
        ? active.clockNanos
        : RobotController.getMonotonicTime();
  }

  private final class HeadlessDrive implements Mechanism {
    @Override
    public Scheduler getRegisteredScheduler() {
      return scheduler;
    }

    @Override
    public boolean controllableDuringDisabled() {
      return true;
    }

    @Override
    public String getName() {
      return "YAPL Headless Drive";
    }
  }
}
