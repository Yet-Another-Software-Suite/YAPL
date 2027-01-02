// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.verify;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import yapl.core.AllianceFlipper;
import yapl.core.FieldCoordinateSystem;
import yapl.core.MotionConstraints;
import yapl.core.config.MotionProfile;
import yapl.core.config.PathingConfig;
import yapl.core.config.PidGains;
import yapl.core.config.RobotPhysicalSpec;
import yapl.core.nav.NavGrid;
import yapl.core.trajectory.YaplPathConstraintValidator.ValidationReport;

/**
 * Checks that a robot's pathing configuration makes sense before it drives.
 *
 * <p>The checks never throw for a bad value. They collect every problem into a {@link
 * ValidationReport}, so a test can print all of them at once. Passing {@code null} where an object
 * is needed is a programming error and throws {@link NullPointerException}.
 *
 * <p>{@link MotionConstraints}, {@link MotionProfile} and {@link PidGains} already refuse bad
 * numbers when they are created, but they stop at the first one. Use {@link #validateLimits(double,
 * double, double, double)}, {@link #validateGeometry(double, double)} and {@link
 * #validateGains(Map)} on raw numbers, such as values from a dashboard or a file. Module positions
 * and coordinate systems are not checked anywhere else.
 */
public final class YaplConfigInvariantsValidator {
  private static final double FIELD_SIZE_TOLERANCE_METERS = 1e-6;

  private YaplConfigInvariantsValidator() {}

  /**
   * Runs every check on a complete setup.
   *
   * @param config robot configuration
   * @param constraints limits passed to the path commands
   * @param expectedSystem coordinate system the robot program uses for its poses
   * @param grid grid used by the pathfinder
   * @param flipper alliance flipper used by the controller
   * @return report with every violation found
   */
  public static ValidationReport validate(
      PathingConfig config,
      MotionConstraints constraints,
      FieldCoordinateSystem expectedSystem,
      NavGrid grid,
      AllianceFlipper flipper) {
    Objects.requireNonNull(config, "config must not be null");
    Objects.requireNonNull(constraints, "constraints must not be null");
    MotionProfile profile = config.motionProfile();
    List<String> out = new ArrayList<>();
    out.addAll(
        validateLimits(
                profile.maxLinearVelocityMps(),
                profile.maxLinearAccelerationMps2(),
                profile.maxAngularVelocityRadPerSec(),
                profile.maxAngularAccelerationRadPerSec2())
            .violations());
    out.addAll(
        validateLimits(
                constraints.maxLinearMps(),
                constraints.maxLinearAccelMps2(),
                constraints.maxAngularRadPerSec(),
                constraints.maxAngularAccelRadPerSec2())
            .violations());
    out.addAll(validateGeometry(config.physicalSpec()).violations());
    Map<String, Double> gains = new LinkedHashMap<>();
    putGains(gains, "translationPid", config.translationPid());
    putGains(gains, "rotationPid", config.rotationPid());
    putGains(gains, "crossTrackPid", config.crossTrackPid());
    out.addAll(validateGains(gains).violations());
    out.addAll(validateFieldAlignment(expectedSystem, grid, flipper).violations());
    return ValidationReport.of(out);
  }

  /**
   * Checks that all four motion limits are positive and finite.
   *
   * @param maxLinearMps top linear speed in m/s
   * @param maxLinearAccelMps2 top linear acceleration in m/s^2
   * @param maxAngularRadPerSec top angular speed in rad/s
   * @param maxAngularAccelRadPerSec2 top angular acceleration in rad/s^2
   * @return report with one violation per bad limit
   */
  public static ValidationReport validateLimits(
      double maxLinearMps,
      double maxLinearAccelMps2,
      double maxAngularRadPerSec,
      double maxAngularAccelRadPerSec2) {
    List<String> out = new ArrayList<>();
    checkPositive(out, "maxLinearMps", maxLinearMps);
    checkPositive(out, "maxLinearAccelMps2", maxLinearAccelMps2);
    checkPositive(out, "maxAngularRadPerSec", maxAngularRadPerSec);
    checkPositive(out, "maxAngularAccelRadPerSec2", maxAngularAccelRadPerSec2);
    return ValidationReport.of(out);
  }

  /**
   * Checks that the wheelbase and trackwidth are positive and finite.
   *
   * @param wheelbaseMeters front-to-back distance between module centers in meters
   * @param trackwidthMeters left-to-right distance between module centers in meters
   * @return report with one violation per bad distance
   */
  public static ValidationReport validateGeometry(double wheelbaseMeters, double trackwidthMeters) {
    List<String> out = new ArrayList<>();
    checkPositive(out, "wheelbase", wheelbaseMeters);
    checkPositive(out, "trackwidth", trackwidthMeters);
    return ValidationReport.of(out);
  }

  /**
   * Checks the module positions of a robot ({@code +X} forward, {@code +Y} left).
   *
   * <p>On each side, the front module must be ahead of the back module. On each end, the left
   * module must be to the left of the right module. These fail when modules are swapped or a sign is
   * wrong. None of the four distances may be larger than the bumpers, which usually means that the
   * positions are in inches.
   *
   * @param spec physical robot description
   * @return report with every violation found
   */
  public static ValidationReport validateGeometry(RobotPhysicalSpec spec) {
    Objects.requireNonNull(spec, "spec must not be null");
    List<String> out = new ArrayList<>();
    double length = spec.robotLengthMeters();
    double width = spec.robotWidthMeters();
    checkSpan(out, "left wheelbase (FL x - BL x)", spec.flModuleX() - spec.blModuleX(), length);
    checkSpan(out, "right wheelbase (FR x - BR x)", spec.frModuleX() - spec.brModuleX(), length);
    checkSpan(out, "front trackwidth (FL y - FR y)", spec.flModuleY() - spec.frModuleY(), width);
    checkSpan(out, "back trackwidth (BL y - BR y)", spec.blModuleY() - spec.brModuleY(), width);
    return ValidationReport.of(out);
  }

  /**
   * Checks that every gain is finite and not negative. A negative gain drives away from the target.
   *
   * @param gainsByName gains with the names to show in violations
   * @return report with one violation per bad gain, in the map's order
   */
  public static ValidationReport validateGains(Map<String, Double> gainsByName) {
    Objects.requireNonNull(gainsByName, "gainsByName must not be null");
    List<String> out = new ArrayList<>();
    gainsByName.forEach(
        (name, value) -> {
          if (value == null || !Double.isFinite(value) || value < 0.0) {
            out.add("gain " + name + " must be finite and >= 0, got " + value);
          }
        });
    return ValidationReport.of(out);
  }

  /**
   * Checks that the grid and the flipper use the coordinate system the robot program expects, on a
   * field of the same size.
   *
   * <p>Pass {@link FieldCoordinateSystem#CENTER_RED} for a WPILib 2027 program. Pass {@link
   * FieldCoordinateSystem#BLUE_WALL} only if the whole program, including the pose estimator, still
   * uses the 2023-2026 origin.
   *
   * @param expectedSystem coordinate system the robot program uses for its poses
   * @param grid grid used by the pathfinder
   * @param flipper alliance flipper used by the controller
   * @return report with every violation found
   */
  public static ValidationReport validateFieldAlignment(
      FieldCoordinateSystem expectedSystem, NavGrid grid, AllianceFlipper flipper) {
    Objects.requireNonNull(expectedSystem, "expectedSystem must not be null");
    Objects.requireNonNull(grid, "grid must not be null");
    Objects.requireNonNull(flipper, "flipper must not be null");
    List<String> out = new ArrayList<>();
    checkSystem(out, "NavGrid", grid.getCoordinateSystem(), expectedSystem);
    checkSystem(out, "AllianceFlipper", flipper.getCoordinateSystem(), expectedSystem);
    checkSameSize(out, "field length", grid.getFieldLengthMeters(), flipper.getFieldLengthMeters());
    checkSameSize(out, "field width", grid.getFieldWidthMeters(), flipper.getFieldWidthMeters());
    return ValidationReport.of(out);
  }

  private static void putGains(Map<String, Double> gains, String name, PidGains pid) {
    gains.put(name + ".kP", pid.kP());
    gains.put(name + ".kI", pid.kI());
    gains.put(name + ".kD", pid.kD());
    gains.put(name + ".iZone", pid.iZone());
  }

  private static boolean checkPositive(List<String> out, String name, double value) {
    if (Double.isFinite(value) && value > 0.0) {
      return true;
    }
    out.add(name + " must be finite and > 0, got " + value);
    return false;
  }

  private static void checkSpan(List<String> out, String name, double span, double bumperMeters) {
    if (checkPositive(out, name, span) && span > bumperMeters) {
      out.add(name + " is " + span + " m, larger than the bumpers (" + bumperMeters + " m)");
    }
  }

  private static void checkSystem(
      List<String> out, String part, FieldCoordinateSystem actual, FieldCoordinateSystem expected) {
    if (actual != expected) {
      out.add(part + " uses " + actual + " but the robot program uses " + expected);
    }
  }

  private static void checkSameSize(List<String> out, String name, double grid, double flipper) {
    if (Math.abs(grid - flipper) > FIELD_SIZE_TOLERANCE_METERS) {
      out.add(name + " is " + grid + " m in NavGrid but " + flipper + " m in AllianceFlipper");
    }
  }
}
