// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Objects;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.AllianceFlipper;
import yapl.core.FieldCoordinateSystem;
import yapl.core.MotionConstraints;

/**
 * Checks a list of {@link TrajectorySample}s before a robot drives it.
 *
 * <p>{@link #validate(List, ConstraintEnvelope)} never throws for a bad path. It collects every
 * problem into a {@link ValidationReport}, so a test or a deploy check can print all of them at
 * once. The checks are:
 *
 * <ul>
 *   <li>the path has at least one sample, and no sample is {@code null};
 *   <li>each timestamp is strictly later than the one before it;
 *   <li>X, Y, heading, {@code vx}, {@code vy} and {@code omega} are finite (not NaN or infinite);
 *   <li>the linear speed {@code hypot(vx, vy)} of each sample is at most the envelope's maximum;
 *   <li>the linear acceleration between two neighboring samples, {@code |v2 - v1| / (t2 - t1)} of
 *       the field velocity vectors, is at most the envelope's maximum;
 *   <li>the X and Y of each pose are inside the field rectangle, edges included.
 * </ul>
 *
 * <p>The acceleration is a finite difference, which is the average over the gap between the two
 * samples. The true peak can only be higher, so a reported acceleration violation is always real.
 * It counts turning as well as speeding up and slowing down, like {@code
 * CoupledSwerveAccelLimiter}. Limits are compared without extra margin, so pass the limits the path
 * must stay under, not the robot's absolute maximum.
 *
 * <p>The field check uses the robot center only. It does not add the bumper size.
 */
public final class YaplPathConstraintValidator {
  /** Relative slack for floating-point rounding when comparing a value with a limit. */
  private static final double RELATIVE_TOLERANCE = 1e-9;

  private YaplPathConstraintValidator() {}

  /**
   * Speed, acceleration and field limits that a path must stay within.
   *
   * @param maxLinearSpeedMps top linear speed in m/s (positive and finite)
   * @param maxLinearAccelMps2 top linear acceleration in m/s^2 (positive and finite)
   * @param fieldLengthMeters field length along X in meters (positive and finite)
   * @param fieldWidthMeters field width along Y in meters (positive and finite)
   * @param coordinateSystem coordinate system the sample poses are in
   */
  public record ConstraintEnvelope(
      double maxLinearSpeedMps,
      double maxLinearAccelMps2,
      double fieldLengthMeters,
      double fieldWidthMeters,
      FieldCoordinateSystem coordinateSystem) {
    /** Checks that every limit is positive and finite and the coordinate system is set. */
    public ConstraintEnvelope {
      requirePositiveFinite(maxLinearSpeedMps, "maxLinearSpeedMps");
      requirePositiveFinite(maxLinearAccelMps2, "maxLinearAccelMps2");
      requirePositiveFinite(fieldLengthMeters, "fieldLengthMeters");
      requirePositiveFinite(fieldWidthMeters, "fieldWidthMeters");
      Objects.requireNonNull(coordinateSystem, "coordinateSystem must not be null");
    }

    /**
     * Returns an envelope on the 2026 welded field ({@code 16.541 m} by {@code 8.069 m}) with
     * {@link FieldCoordinateSystem#CENTER_RED} poses, the same default field as {@link AutoPath}.
     *
     * @param maxLinearSpeedMps top linear speed in m/s
     * @param maxLinearAccelMps2 top linear acceleration in m/s^2
     * @return envelope on the default field
     */
    public static ConstraintEnvelope onDefaultField(
        double maxLinearSpeedMps, double maxLinearAccelMps2) {
      return new ConstraintEnvelope(
          maxLinearSpeedMps,
          maxLinearAccelMps2,
          AutoPath.DEFAULT_FIELD_LENGTH_METERS,
          AutoPath.DEFAULT_FIELD_WIDTH_METERS,
          FieldCoordinateSystem.CENTER_RED);
    }

    /**
     * Returns an envelope that uses the linear limits of {@code constraints} and the field size
     * and coordinate system of {@code flipper}.
     *
     * @param constraints source of {@code maxLinearMps} and {@code maxLinearAccelMps2}
     * @param flipper source of the field length, width and coordinate system
     * @return envelope matching the robot's motion limits and field
     */
    public static ConstraintEnvelope of(MotionConstraints constraints, AllianceFlipper flipper) {
      Objects.requireNonNull(constraints, "constraints must not be null");
      Objects.requireNonNull(flipper, "flipper must not be null");
      return new ConstraintEnvelope(
          constraints.maxLinearMps(),
          constraints.maxLinearAccelMps2(),
          flipper.getFieldLengthMeters(),
          flipper.getFieldWidthMeters(),
          flipper.getCoordinateSystem());
    }

    /** Returns the lowest X on the field in meters. */
    public double minXMeters() {
      return coordinateSystem.minX(fieldLengthMeters);
    }

    /** Returns the highest X on the field in meters. */
    public double maxXMeters() {
      return minXMeters() + fieldLengthMeters;
    }

    /** Returns the lowest Y on the field in meters. */
    public double minYMeters() {
      return coordinateSystem.minY(fieldWidthMeters);
    }

    /** Returns the highest Y on the field in meters. */
    public double maxYMeters() {
      return minYMeters() + fieldWidthMeters;
    }
  }

  /**
   * Result of {@link #validate(List, ConstraintEnvelope)}.
   *
   * @param valid {@code true} when the path broke no rule, which is when {@code violations} is
   *     empty
   * @param violations one readable message per problem, in sample order; unmodifiable
   */
  public record ValidationReport(boolean valid, List<String> violations) {
    /** Copies {@code violations} and checks that {@code valid} agrees with it. */
    public ValidationReport {
      violations = List.copyOf(Objects.requireNonNull(violations, "violations must not be null"));
      if (valid != violations.isEmpty()) {
        throw new IllegalArgumentException(
            "valid must be true exactly when there are no violations, got valid="
                + valid
                + " with "
                + violations.size()
                + " violation(s)");
      }
    }

    /**
     * Returns a report for a list of violation messages.
     *
     * @param violations messages, empty for a valid path
     * @return report that is valid exactly when {@code violations} is empty
     */
    public static ValidationReport of(List<String> violations) {
      Objects.requireNonNull(violations, "violations must not be null");
      return new ValidationReport(violations.isEmpty(), violations);
    }
  }

  /**
   * Checks {@code samples} against {@code envelope}. See the class description for the rules.
   *
   * <p>A sample with a non-finite value is reported once for that value and skipped by the checks
   * that need it. A pair of samples whose timestamps do not increase is not checked for
   * acceleration.
   *
   * @param samples samples in driving order
   * @param envelope limits the samples must stay within
   * @return report with every violation found
   * @throws NullPointerException if {@code samples} or {@code envelope} is {@code null}
   */
  public static ValidationReport validate(
      List<TrajectorySample> samples, ConstraintEnvelope envelope) {
    Objects.requireNonNull(samples, "samples must not be null");
    Objects.requireNonNull(envelope, "envelope must not be null");
    List<String> violations = new ArrayList<>();
    if (samples.isEmpty()) {
      violations.add("path has no samples: at least one is needed");
      return ValidationReport.of(violations);
    }

    TrajectorySample previous = null;
    int previousIndex = -1;
    for (int i = 0; i < samples.size(); i++) {
      TrajectorySample sample = samples.get(i);
      if (sample == null) {
        violations.add("sample " + i + " is null");
        continue;
      }
      boolean velocityFinite = checkFinite(i, sample, violations);
      checkSpeed(i, sample, velocityFinite, envelope, violations);
      checkFieldBounds(i, sample, envelope, violations);
      if (previous != null) {
        checkPair(previousIndex, previous, i, sample, envelope, violations);
      }
      previous = sample;
      previousIndex = i;
    }
    return ValidationReport.of(violations);
  }

  /** Reports non-finite values and returns whether the velocity vector is finite. */
  private static boolean checkFinite(int index, TrajectorySample sample, List<String> out) {
    Pose2d pose = sample.pose();
    Rotation2d heading = pose.getRotation();
    ChassisVelocities v = sample.fieldVelocities();
    List<String> bad = new ArrayList<>();
    addIfNotFinite(bad, "x", pose.getX());
    addIfNotFinite(bad, "y", pose.getY());
    if (!Double.isFinite(heading.getCos()) || !Double.isFinite(heading.getSin())) {
      bad.add("heading (cos=" + heading.getCos() + ", sin=" + heading.getSin() + ")");
    }
    addIfNotFinite(bad, "vx", v.vx);
    addIfNotFinite(bad, "vy", v.vy);
    addIfNotFinite(bad, "omega", v.omega);
    if (!bad.isEmpty()) {
      out.add(label(index, sample) + ": non-finite " + String.join(", ", bad));
    }
    return Double.isFinite(v.vx) && Double.isFinite(v.vy);
  }

  private static void checkSpeed(
      int index,
      TrajectorySample sample,
      boolean velocityFinite,
      ConstraintEnvelope envelope,
      List<String> out) {
    if (!velocityFinite) {
      return;
    }
    ChassisVelocities v = sample.fieldVelocities();
    double speed = Math.hypot(v.vx, v.vy);
    if (exceeds(speed, envelope.maxLinearSpeedMps())) {
      out.add(
          String.format(
              Locale.ROOT,
              "%s: linear speed %.6f m/s is above the max %.6f m/s",
              label(index, sample),
              speed,
              envelope.maxLinearSpeedMps()));
    }
  }

  private static void checkFieldBounds(
      int index, TrajectorySample sample, ConstraintEnvelope envelope, List<String> out) {
    double x = sample.pose().getX();
    double y = sample.pose().getY();
    if (!Double.isFinite(x) || !Double.isFinite(y)) {
      return;
    }
    boolean insideX = x >= envelope.minXMeters() && x <= envelope.maxXMeters();
    boolean insideY = y >= envelope.minYMeters() && y <= envelope.maxYMeters();
    if (!insideX || !insideY) {
      out.add(
          String.format(
              Locale.ROOT,
              "%s: pose (%.6f, %.6f) m is outside the field"
                  + " (x from %.6f to %.6f m, y from %.6f to %.6f m, %s)",
              label(index, sample),
              x,
              y,
              envelope.minXMeters(),
              envelope.maxXMeters(),
              envelope.minYMeters(),
              envelope.maxYMeters(),
              envelope.coordinateSystem()));
    }
  }

  /** Checks timestamp order and the average acceleration between two neighboring samples. */
  private static void checkPair(
      int previousIndex,
      TrajectorySample previous,
      int index,
      TrajectorySample sample,
      ConstraintEnvelope envelope,
      List<String> out) {
    double dt = sample.timestampSeconds() - previous.timestampSeconds();
    if (!(dt > 0.0)) {
      out.add(
          String.format(
              Locale.ROOT,
              "%s: timestamp is not after sample %d (t=%.6f s); timestamps must strictly increase",
              label(index, sample),
              previousIndex,
              previous.timestampSeconds()));
      return;
    }
    ChassisVelocities v0 = previous.fieldVelocities();
    ChassisVelocities v1 = sample.fieldVelocities();
    double dvx = v1.vx - v0.vx;
    double dvy = v1.vy - v0.vy;
    if (!Double.isFinite(dvx) || !Double.isFinite(dvy)) {
      return;
    }
    double accel = Math.hypot(dvx, dvy) / dt;
    if (exceeds(accel, envelope.maxLinearAccelMps2())) {
      out.add(
          String.format(
              Locale.ROOT,
              "samples %d-%d (t=%.6f to %.6f s): linear acceleration %.6f m/s^2"
                  + " is above the max %.6f m/s^2",
              previousIndex,
              index,
              previous.timestampSeconds(),
              sample.timestampSeconds(),
              accel,
              envelope.maxLinearAccelMps2()));
    }
  }

  private static boolean exceeds(double value, double limit) {
    return value > limit + RELATIVE_TOLERANCE * Math.max(1.0, limit);
  }

  private static void addIfNotFinite(List<String> bad, String name, double value) {
    if (!Double.isFinite(value)) {
      bad.add(name + "=" + value);
    }
  }

  private static String label(int index, TrajectorySample sample) {
    return String.format(Locale.ROOT, "sample %d (t=%.6f s)", index, sample.timestampSeconds());
  }

  private static void requirePositiveFinite(double value, String name) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(name + " must be positive and finite, got " + value);
    }
  }
}
