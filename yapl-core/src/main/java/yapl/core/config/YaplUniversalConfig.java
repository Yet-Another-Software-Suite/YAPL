// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import java.io.IOException;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.EnumMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;

/**
 * Single source of truth for a team's drivetrain, motion limits, and controller gains across
 * PathPlanner, BLine, Choreo, and YAPL.
 *
 * <p>Teams can either declare everything directly in Java via {@link #builder()} or pull existing
 * hardware values from their swerve drive configuration via {@link #builderFromYagsl(Path)}, {@link
 * #builderFromYams(Object)}, or {@link #builderFromCtre(Object, Object, Object, Object)}, then
 * supply only the remaining fields and attach optional per-library {@link YaplConfigOverride}
 * modifiers.
 */
public final class YaplUniversalConfig {

  /** Source used to initialize a {@link YaplUniversalConfig.Builder}. */
  public enum ImportSource {
    HARDCODED,
    YAGSL,
    YAMS,
    CTRE
  }

  /**
   * Describes a single configuration field, its builder method, whether it is currently populated,
   * and which library or YAPL capability uses it.
   */
  public record FieldRequirement(
      String fieldName, String builderMethod, boolean present, String capabilityNote) {
    public FieldRequirement {
      Objects.requireNonNull(fieldName, "fieldName must not be null");
      Objects.requireNonNull(builderMethod, "builderMethod must not be null");
      Objects.requireNonNull(capabilityNote, "capabilityNote must not be null");
    }
  }

  /** Per-tool readiness summary showing missing required and optional fields. */
  public record ToolReadiness(
      YaplLibraryConfig.Target target,
      boolean ready,
      List<FieldRequirement> missingRequired,
      List<FieldRequirement> missingOptional) {
    public ToolReadiness {
      Objects.requireNonNull(target, "target must not be null");
      missingRequired = List.copyOf(Objects.requireNonNull(missingRequired, "missingRequired"));
      missingOptional = List.copyOf(Objects.requireNonNull(missingOptional, "missingOptional"));
    }
  }

  /**
   * Structured completeness report produced by {@link Builder#inspectCompleteness()} showing what
   * was imported automatically, what is still missing overall, and readiness for PathPlanner,
   * BLine, Choreo, and YAPL.
   */
  public record ConfigCompletenessReport(
      ImportSource source,
      List<String> importedFields,
      List<FieldRequirement> allMissingRequired,
      Map<YaplLibraryConfig.Target, ToolReadiness> toolReadiness) {

    public ConfigCompletenessReport {
      Objects.requireNonNull(source, "source must not be null");
      importedFields = List.copyOf(Objects.requireNonNull(importedFields, "importedFields"));
      allMissingRequired =
          List.copyOf(Objects.requireNonNull(allMissingRequired, "allMissingRequired"));
      toolReadiness = Collections.unmodifiableMap(new EnumMap<>(toolReadiness));
    }

    /** Returns true when all required universal configuration fields are present. */
    public boolean isComplete() {
      return allMissingRequired.isEmpty();
    }

    /** Returns true when every required field for {@code target} is present. */
    public boolean isReadyFor(YaplLibraryConfig.Target target) {
      ToolReadiness r = toolReadiness.get(target);
      return r != null && r.ready();
    }

    /** Formats a human-readable checklist of imported fields, missing fields, and tool status. */
    public String formatSummary() {
      StringBuilder sb = new StringBuilder();
      sb.append("YAPL Universal Config Completeness (source=").append(source).append(")\n");
      if (!importedFields.isEmpty()) {
        sb.append("Imported automatically: ")
            .append(String.join(", ", importedFields))
            .append('\n');
      }
      if (allMissingRequired.isEmpty()) {
        sb.append("All required fields are set.\n");
      } else {
        sb.append("Missing required fields:\n");
        for (FieldRequirement req : allMissingRequired) {
          sb.append(" - ")
              .append(req.fieldName())
              .append(" -> call ")
              .append(req.builderMethod())
              .append(" (")
              .append(req.capabilityNote())
              .append(")\n");
        }
      }
      for (YaplLibraryConfig.Target target : YaplLibraryConfig.Target.values()) {
        ToolReadiness tr = toolReadiness.get(target);
        if (tr == null) {
          continue;
        }
        sb.append("Target ").append(target).append(": ").append(tr.ready() ? "READY" : "MISSING");
        if (!tr.missingRequired().isEmpty()) {
          sb.append(" [required: ");
          for (int i = 0; i < tr.missingRequired().size(); i++) {
            if (i > 0) {
              sb.append(", ");
            }
            sb.append(tr.missingRequired().get(i).builderMethod());
          }
          sb.append(']');
        }
        if (!tr.missingOptional().isEmpty()) {
          sb.append(" [optional for full features: ");
          for (int i = 0; i < tr.missingOptional().size(); i++) {
            if (i > 0) {
              sb.append(", ");
            }
            sb.append(tr.missingOptional().get(i).builderMethod());
          }
          sb.append(']');
        }
        sb.append('\n');
      }
      return sb.toString();
    }
  }

  private final ImportSource source;
  private final YaplRobotPhysicalSpec basePhysicalSpec;
  private final YaplMotionProfile baseMotionProfile;
  private final YaplPidGains baseTranslationPid;
  private final YaplPidGains baseRotationPid;
  private final YaplPidGains baseCrossTrackPid;
  private final Map<YaplLibraryConfig.Target, YaplConfigOverride> overrides;

  private YaplUniversalConfig(
      ImportSource source,
      YaplRobotPhysicalSpec basePhysicalSpec,
      YaplMotionProfile baseMotionProfile,
      YaplPidGains baseTranslationPid,
      YaplPidGains baseRotationPid,
      YaplPidGains baseCrossTrackPid,
      Map<YaplLibraryConfig.Target, YaplConfigOverride> overrides) {
    this.source = source;
    this.basePhysicalSpec = basePhysicalSpec;
    this.baseMotionProfile = baseMotionProfile;
    this.baseTranslationPid = baseTranslationPid;
    this.baseRotationPid = baseRotationPid;
    this.baseCrossTrackPid = baseCrossTrackPid;
    this.overrides = Collections.unmodifiableMap(new EnumMap<>(overrides));
  }

  /**
   * Starts a standalone hardcoded {@link Builder} with no external config imports.
   *
   * <p><b>Imported automatically:</b> None (all values are declared directly in Java).
   *
   * <p><b>Tool &amp; YAPL capability requirements:</b>
   *
   * <ul>
   *   <li><b>PathPlanner:</b> {@code robotMassKg}, {@code robotMoiKgM2}, {@code
   *       driveWheelRadiusMeters}, {@code driveGearing}, {@code maxDriveSpeedMps}, {@code
   *       wheelCof}, {@code driveMotorType}, {@code driveCurrentLimitAmps}, {@code
   *       moduleLocations}, {@code bumperSizeMeters}, {@code maxLinearVelocityMps}, {@code
   *       maxLinearAccelerationMps2}, {@code maxAngularVelocityRadPerSec}, {@code
   *       maxAngularAccelerationRadPerSec2}. Optional: {@code bumperOffsetMeters}, {@code
   *       nominalVoltage}, {@code translationPid}, {@code rotationPid}.
   *   <li><b>BLine:</b> {@code maxLinearVelocityMps}, {@code maxLinearAccelerationMps2}, {@code
   *       maxAngularVelocityRadPerSec}, {@code maxAngularAccelerationRadPerSec2}, {@code
   *       bumperSizeMeters} (for {@code project.json}). Optional (defaults provided): {@code
   *       endTranslationToleranceMeters}, {@code endRotationToleranceRad}, {@code
   *       intermediateHandoffRadiusMeters}, {@code translationPid}, {@code rotationPid}, {@code
   *       crossTrackPid}.
   *   <li><b>Choreo:</b> {@code robotMassKg}, {@code robotMoiKgM2}, {@code
   *       driveWheelRadiusMeters}, {@code driveGearing}, {@code wheelCof}, {@code
   *       motorMaxAngularVelocityRadPerSec}, {@code motorMaxTorqueNm}, left-right symmetric {@code
   *       moduleLocations}, {@code bumperSizeMeters}. Optional: {@code bumperOffsetMeters}, {@code
   *       translationPid}, {@code rotationPid}.
   *   <li><b>YAPL (full built-in capabilities):</b> Core physical and motion limits plus optional
   *       {@code bumperOffsetMeters} (asymmetric bumper inflation), {@code crossTrackPid} and
   *       {@code intermediateHandoffRadiusMeters} (polyline/t-ratio handoffs), and {@code
   *       robotMassKg}/{@code robotMoiKgM2}/{@code wheelCof} (coupled swerve acceleration
   *       limiting).
   * </ul>
   */
  public static Builder builder() {
    return new Builder(ImportSource.HARDCODED);
  }

  /**
   * Starts a {@link Builder} pre-populated from a team's YAGSL {@code deploy/swerve/} directory
   * (supports both YAGSL 2027 and pre-2026.8.05 legacy JSON schemas).
   *
   * <p><b>Imported automatically from YAGSL:</b> {@code driveWheelRadiusMeters}, {@code
   * driveGearing}, {@code driveCurrentLimitAmps}, all four {@code moduleLocations}, {@code
   * driveMotorType} (mapped from device type string), and when present in legacy schemas: {@code
   * robotMassKg}, {@code wheelCof}, {@code nominalVoltage}, {@code maxDriveSpeedMps}, and {@code
   * rotationPid}.
   *
   * <p><b>Typically still required after import:</b> {@code robotMassKg}, {@code robotMoiKgM2},
   * {@code wheelCof}, {@code maxDriveSpeedMps}, {@code motorMaxAngularVelocityRadPerSec}, {@code
   * motorMaxTorqueNm}, {@code bumperSizeMeters}, {@code maxLinearVelocityMps}, {@code
   * maxLinearAccelerationMps2}, {@code maxAngularVelocityRadPerSec}, and {@code
   * maxAngularAccelerationRadPerSec2}. Call {@link Builder#inspectCompleteness()} to print the
   * exact missing fields for your directory.
   *
   * <p><b>Optional for full YAPL / BLine / PathPlanner / Choreo features:</b> {@code
   * bumperOffsetMeters}, {@code translationPid}, {@code rotationPid}, {@code crossTrackPid}, {@code
   * endTranslationToleranceMeters}, {@code endRotationToleranceRad}, and {@code
   * intermediateHandoffRadiusMeters}.
   *
   * @param swerveDir path to {@code src/main/deploy/swerve}
   * @throws IOException if {@code swervedrive.json} cannot be read
   */
  public static Builder builderFromYagsl(Path swerveDir) throws IOException {
    Builder b = new Builder(ImportSource.YAGSL);
    return YagslConfigImporter.importInto(swerveDir, b);
  }

  /**
   * Starts a {@link Builder} pre-populated from a YAMS {@code SwerveDriveConfig} (Commands v2 or
   * Commands v3) using zero-dependency reflection.
   *
   * <p><b>Imported automatically from YAMS (when configured on the drive config):</b> all four
   * {@code moduleLocations}, {@code driveWheelRadiusMeters}, {@code driveGearing}, {@code
   * driveCurrentLimitAmps}, {@code maxDriveSpeedMps}, {@code translationPid}, and {@code
   * rotationPid}.
   *
   * <p><b>Still required after import:</b> {@code robotMassKg}, {@code robotMoiKgM2}, {@code
   * wheelCof}, {@code driveMotorType}, {@code motorMaxAngularVelocityRadPerSec}, {@code
   * motorMaxTorqueNm}, {@code bumperSizeMeters}, {@code maxLinearVelocityMps}, {@code
   * maxLinearAccelerationMps2}, {@code maxAngularVelocityRadPerSec}, and {@code
   * maxAngularAccelerationRadPerSec2}. Call {@link Builder#inspectCompleteness()} to inspect
   * readiness per tool.
   *
   * <p><b>Optional for full YAPL / BLine features:</b> {@code bumperOffsetMeters}, {@code
   * crossTrackPid}, {@code nominalVoltage}, {@code endTranslationToleranceMeters}, {@code
   * endRotationToleranceRad}, and {@code intermediateHandoffRadiusMeters}.
   *
   * @param yamsSwerveDriveConfig team's YAMS {@code SwerveDriveConfig} object
   */
  public static Builder builderFromYams(Object yamsSwerveDriveConfig) {
    Builder b = new Builder(ImportSource.YAMS);
    return YamsSwerveConfigImporter.importInto(yamsSwerveDriveConfig, b);
  }

  /**
   * Starts a {@link Builder} pre-populated from CTRE Phoenix 6 {@code TunerConstants} ({@code
   * FrontLeft}, {@code FrontRight}, {@code BackLeft}, {@code BackRight} {@code
   * SwerveModuleConstants}) using zero-dependency reflection.
   *
   * <p><b>Imported automatically from CTRE {@code SwerveModuleConstants}:</b> all four {@code
   * moduleLocations} ({@code LocationX}/{@code LocationY}), {@code driveWheelRadiusMeters} ({@code
   * WheelRadius}), {@code driveGearing} ({@code DriveMotorGearRatio}), {@code
   * driveCurrentLimitAmps} ({@code SlipCurrent}), and {@code maxDriveSpeedMps} ({@code
   * SpeedAt12Volts}).
   *
   * <p><b>Still required after import:</b> {@code robotMassKg}, {@code robotMoiKgM2}, {@code
   * wheelCof}, {@code driveMotorType} (e.g. {@code "krakenX60FOC"}), {@code
   * motorMaxAngularVelocityRadPerSec}, {@code motorMaxTorqueNm}, {@code bumperSizeMeters}, {@code
   * maxLinearVelocityMps}, {@code maxLinearAccelerationMps2}, {@code maxAngularVelocityRadPerSec},
   * and {@code maxAngularAccelerationRadPerSec2}. Call {@link Builder#inspectCompleteness()} to
   * verify readiness per tool.
   *
   * <p><b>Optional for full YAPL / BLine / PathPlanner / Choreo features:</b> {@code
   * bumperOffsetMeters}, {@code translationPid}, {@code rotationPid}, {@code crossTrackPid}, {@code
   * nominalVoltage}, {@code endTranslationToleranceMeters}, {@code endRotationToleranceRad}, and
   * {@code intermediateHandoffRadiusMeters}.
   *
   * @param frontLeft CTRE {@code TunerConstants.FrontLeft}
   * @param frontRight CTRE {@code TunerConstants.FrontRight}
   * @param backLeft CTRE {@code TunerConstants.BackLeft}
   * @param backRight CTRE {@code TunerConstants.BackRight}
   */
  public static Builder builderFromCtre(
      Object frontLeft, Object frontRight, Object backLeft, Object backRight) {
    Builder b = new Builder(ImportSource.CTRE);
    return CtreSwerveConfigImporter.importInto(frontLeft, frontRight, backLeft, backRight, b);
  }

  /** Returns the source used to build this universal configuration. */
  public ImportSource source() {
    return source;
  }

  /** Returns the base (un-overridden) physical robot specification. */
  public YaplRobotPhysicalSpec basePhysicalSpec() {
    return basePhysicalSpec;
  }

  /** Returns the base (un-overridden) motion profile. */
  public YaplMotionProfile baseMotionProfile() {
    return baseMotionProfile;
  }

  /** Returns the base translation PID gains. */
  public YaplPidGains baseTranslationPid() {
    return baseTranslationPid;
  }

  /** Returns the base rotation PID gains. */
  public YaplPidGains baseRotationPid() {
    return baseRotationPid;
  }

  /** Returns the base cross-track PID gains. */
  public YaplPidGains baseCrossTrackPid() {
    return baseCrossTrackPid;
  }

  /** Returns a new {@link YaplUniversalConfig} with an additional PathPlanner override chained. */
  public YaplUniversalConfig withPathPlannerOverride(YaplConfigOverride override) {
    return withOverride(YaplLibraryConfig.Target.PATHPLANNER, override);
  }

  /** Returns a new {@link YaplUniversalConfig} with an additional BLine override chained. */
  public YaplUniversalConfig withBLineOverride(YaplConfigOverride override) {
    return withOverride(YaplLibraryConfig.Target.BLINE, override);
  }

  /** Returns a new {@link YaplUniversalConfig} with an additional Choreo override chained. */
  public YaplUniversalConfig withChoreoOverride(YaplConfigOverride override) {
    return withOverride(YaplLibraryConfig.Target.CHOREO, override);
  }

  /** Returns a new {@link YaplUniversalConfig} with an additional YAPL override chained. */
  public YaplUniversalConfig withYaplOverride(YaplConfigOverride override) {
    return withOverride(YaplLibraryConfig.Target.YAPL, override);
  }

  /** Returns the resolved effective configuration for PathPlanner. */
  public YaplLibraryConfig forPathPlanner() {
    return forTarget(YaplLibraryConfig.Target.PATHPLANNER);
  }

  /** Returns the resolved effective configuration for BLine. */
  public YaplLibraryConfig forBLine() {
    return forTarget(YaplLibraryConfig.Target.BLINE);
  }

  /** Returns the resolved effective configuration for Choreo. */
  public YaplLibraryConfig forChoreo() {
    return forTarget(YaplLibraryConfig.Target.CHOREO);
  }

  /** Returns the resolved effective configuration for YAPL. */
  public YaplLibraryConfig forYapl() {
    return forTarget(YaplLibraryConfig.Target.YAPL);
  }

  /** Returns the resolved effective configuration for {@code target}. */
  public YaplLibraryConfig forTarget(YaplLibraryConfig.Target target) {
    Objects.requireNonNull(target, "target must not be null");
    YaplLibraryConfig base =
        new YaplLibraryConfig(
            target,
            basePhysicalSpec,
            baseMotionProfile,
            baseTranslationPid,
            baseRotationPid,
            baseCrossTrackPid);
    YaplConfigOverride override = overrides.getOrDefault(target, YaplConfigOverride.none());
    return override.apply(base);
  }

  private YaplUniversalConfig withOverride(
      YaplLibraryConfig.Target target, YaplConfigOverride override) {
    Objects.requireNonNull(override, "override must not be null");
    Map<YaplLibraryConfig.Target, YaplConfigOverride> next = new EnumMap<>(overrides);
    YaplConfigOverride existing = next.getOrDefault(target, YaplConfigOverride.none());
    next.put(target, existing.andThen(override));
    return new YaplUniversalConfig(
        source,
        basePhysicalSpec,
        baseMotionProfile,
        baseTranslationPid,
        baseRotationPid,
        baseCrossTrackPid,
        next);
  }

  /**
   * Fluent builder for {@link YaplUniversalConfig} with live missing-field inspection and per-tool
   * readiness reporting.
   *
   * <p>Call {@link #inspectCompleteness()} at any time after importing from YAGSL, YAMS, or CTRE to
   * see exactly which fields were pulled automatically, which required fields are still missing for
   * PathPlanner, BLine, Choreo, and YAPL, and which optional fields unlock additional capabilities.
   */
  public static final class Builder {
    private final ImportSource source;
    private final Set<String> importedFields = new LinkedHashSet<>();

    private boolean holonomicMode = true;
    private Double robotMassKg;
    private Double robotMoiKgM2;
    private Double driveWheelRadiusMeters;
    private Double driveGearing;
    private Double maxDriveSpeedMps;
    private Double wheelCof;
    private String driveMotorType;
    private Double driveCurrentLimitAmps;
    private Double motorMaxAngularVelocityRadPerSec;
    private Double motorMaxTorqueNm;
    private Double flModuleX;
    private Double flModuleY;
    private Double frModuleX;
    private Double frModuleY;
    private Double blModuleX;
    private Double blModuleY;
    private Double brModuleX;
    private Double brModuleY;
    private Double robotLengthMeters;
    private Double robotWidthMeters;
    private Double bumperOffsetXMeters;
    private Double bumperOffsetYMeters;
    private Double maxLinearVelocityMps;
    private Double maxLinearAccelerationMps2;
    private Double maxAngularVelocityRadPerSec;
    private Double maxAngularAccelerationRadPerSec2;
    private Double nominalVoltage;
    private Double endTranslationToleranceMeters;
    private Double endRotationToleranceRad;
    private Double intermediateHandoffRadiusMeters;
    private YaplPidGains translationPid;
    private YaplPidGains rotationPid;
    private YaplPidGains crossTrackPid;
    private final Map<YaplLibraryConfig.Target, YaplConfigOverride> overrides =
        new EnumMap<>(YaplLibraryConfig.Target.class);

    private Builder(ImportSource source) {
      this.source = source;
      for (YaplLibraryConfig.Target t : YaplLibraryConfig.Target.values()) {
        this.overrides.put(t, YaplConfigOverride.none());
      }
    }

    /** Copies all physical fields from an existing {@link YaplRobotPhysicalSpec}. */
    public Builder fromPhysicalSpec(YaplRobotPhysicalSpec spec) {
      Objects.requireNonNull(spec, "spec must not be null");
      this.holonomicMode = spec.holonomicMode();
      this.robotMassKg = spec.robotMassKg();
      this.robotMoiKgM2 = spec.robotMoiKgM2();
      this.driveWheelRadiusMeters = spec.driveWheelRadiusMeters();
      this.driveGearing = spec.driveGearing();
      this.maxDriveSpeedMps = spec.maxDriveSpeedMps();
      this.wheelCof = spec.wheelCof();
      this.driveMotorType = spec.driveMotorType();
      this.driveCurrentLimitAmps = spec.driveCurrentLimitAmps();
      this.motorMaxAngularVelocityRadPerSec = spec.motorMaxAngularVelocityRadPerSec();
      this.motorMaxTorqueNm = spec.motorMaxTorqueNm();
      this.flModuleX = spec.flModuleX();
      this.flModuleY = spec.flModuleY();
      this.frModuleX = spec.frModuleX();
      this.frModuleY = spec.frModuleY();
      this.blModuleX = spec.blModuleX();
      this.blModuleY = spec.blModuleY();
      this.brModuleX = spec.brModuleX();
      this.brModuleY = spec.brModuleY();
      this.robotLengthMeters = spec.robotLengthMeters();
      this.robotWidthMeters = spec.robotWidthMeters();
      this.bumperOffsetXMeters = spec.bumperOffsetXMeters();
      this.bumperOffsetYMeters = spec.bumperOffsetYMeters();
      this.maxAngularVelocityRadPerSec = Math.toRadians(spec.defaultMaxAngVelDegPerSec());
      this.maxAngularAccelerationRadPerSec2 = Math.toRadians(spec.defaultMaxAngAccelDegPerSec2());
      return this;
    }

    public Builder holonomicMode(boolean holonomicMode) {
      this.holonomicMode = holonomicMode;
      return this;
    }

    public Builder robotMassKg(double value) {
      this.robotMassKg = value;
      return this;
    }

    public Builder robotMoiKgM2(double value) {
      this.robotMoiKgM2 = value;
      return this;
    }

    public Builder driveWheelRadiusMeters(double value) {
      this.driveWheelRadiusMeters = value;
      return this;
    }

    public Builder driveGearing(double value) {
      this.driveGearing = value;
      return this;
    }

    public Builder maxDriveSpeedMps(double value) {
      this.maxDriveSpeedMps = value;
      return this;
    }

    public Builder wheelCof(double value) {
      this.wheelCof = value;
      return this;
    }

    public Builder driveMotorType(String motorType) {
      this.driveMotorType = motorType;
      return this;
    }

    public Builder driveCurrentLimitAmps(double value) {
      this.driveCurrentLimitAmps = value;
      return this;
    }

    public Builder motorMaxAngularVelocityRadPerSec(double value) {
      this.motorMaxAngularVelocityRadPerSec = value;
      return this;
    }

    public Builder motorMaxTorqueNm(double value) {
      this.motorMaxTorqueNm = value;
      return this;
    }

    public Builder moduleLocations(
        double flX,
        double flY,
        double frX,
        double frY,
        double blX,
        double blY,
        double brX,
        double brY) {
      this.flModuleX = flX;
      this.flModuleY = flY;
      this.frModuleX = frX;
      this.frModuleY = frY;
      this.blModuleX = blX;
      this.blModuleY = blY;
      this.brModuleX = brX;
      this.brModuleY = brY;
      return this;
    }

    /** Convenience helper for symmetric rectangular swerve drivetrains. */
    public Builder symmetricModuleLocations(double halfWheelbaseX, double halfTrackwidthY) {
      return moduleLocations(
          halfWheelbaseX,
          halfTrackwidthY,
          halfWheelbaseX,
          -halfTrackwidthY,
          -halfWheelbaseX,
          halfTrackwidthY,
          -halfWheelbaseX,
          -halfTrackwidthY);
    }

    public Builder bumperSizeMeters(double lengthMeters, double widthMeters) {
      this.robotLengthMeters = lengthMeters;
      this.robotWidthMeters = widthMeters;
      return this;
    }

    public Builder bumperOffsetMeters(double xMeters, double yMeters) {
      this.bumperOffsetXMeters = xMeters;
      this.bumperOffsetYMeters = yMeters;
      return this;
    }

    public Builder maxLinearVelocityMps(double value) {
      this.maxLinearVelocityMps = value;
      return this;
    }

    public Builder maxLinearAccelerationMps2(double value) {
      this.maxLinearAccelerationMps2 = value;
      return this;
    }

    public Builder maxAngularVelocityRadPerSec(double value) {
      this.maxAngularVelocityRadPerSec = value;
      return this;
    }

    public Builder maxAngularVelocityDegPerSec(double degPerSec) {
      this.maxAngularVelocityRadPerSec = Math.toRadians(degPerSec);
      return this;
    }

    public Builder maxAngularAccelerationRadPerSec2(double value) {
      this.maxAngularAccelerationRadPerSec2 = value;
      return this;
    }

    public Builder maxAngularAccelerationDegPerSec2(double degPerSec2) {
      this.maxAngularAccelerationRadPerSec2 = Math.toRadians(degPerSec2);
      return this;
    }

    public Builder nominalVoltage(double value) {
      this.nominalVoltage = value;
      return this;
    }

    public Builder endTranslationToleranceMeters(double value) {
      this.endTranslationToleranceMeters = value;
      return this;
    }

    public Builder endRotationToleranceRad(double value) {
      this.endRotationToleranceRad = value;
      return this;
    }

    public Builder endRotationToleranceDeg(double deg) {
      this.endRotationToleranceRad = Math.toRadians(deg);
      return this;
    }

    public Builder intermediateHandoffRadiusMeters(double value) {
      this.intermediateHandoffRadiusMeters = value;
      return this;
    }

    public Builder translationPid(YaplPidGains gains) {
      this.translationPid = Objects.requireNonNull(gains, "gains must not be null");
      return this;
    }

    public Builder translationPid(double kP, double kI, double kD) {
      return translationPid(new YaplPidGains(kP, kI, kD));
    }

    public Builder rotationPid(YaplPidGains gains) {
      this.rotationPid = Objects.requireNonNull(gains, "gains must not be null");
      return this;
    }

    public Builder rotationPid(double kP, double kI, double kD) {
      return rotationPid(new YaplPidGains(kP, kI, kD));
    }

    public Builder crossTrackPid(YaplPidGains gains) {
      this.crossTrackPid = Objects.requireNonNull(gains, "gains must not be null");
      return this;
    }

    public Builder crossTrackPid(double kP, double kI, double kD) {
      return crossTrackPid(new YaplPidGains(kP, kI, kD));
    }

    /** Chains a PathPlanner-specific override modifier onto this builder. */
    public Builder withPathPlannerOverride(YaplConfigOverride override) {
      return chainOverride(YaplLibraryConfig.Target.PATHPLANNER, override);
    }

    /** Chains a BLine-specific override modifier onto this builder. */
    public Builder withBLineOverride(YaplConfigOverride override) {
      return chainOverride(YaplLibraryConfig.Target.BLINE, override);
    }

    /** Chains a Choreo-specific override modifier onto this builder. */
    public Builder withChoreoOverride(YaplConfigOverride override) {
      return chainOverride(YaplLibraryConfig.Target.CHOREO, override);
    }

    /** Chains a YAPL-specific override modifier onto this builder. */
    public Builder withYaplOverride(YaplConfigOverride override) {
      return chainOverride(YaplLibraryConfig.Target.YAPL, override);
    }

    private Builder chainOverride(YaplLibraryConfig.Target target, YaplConfigOverride override) {
      Objects.requireNonNull(override, "override must not be null");
      this.overrides.put(target, this.overrides.get(target).andThen(override));
      return this;
    }

    /**
     * Inspects which fields were imported automatically, which required fields are still missing,
     * and per-tool readiness for PathPlanner, BLine, Choreo, and YAPL.
     */
    public ConfigCompletenessReport inspectCompleteness() {
      boolean hasModules =
          flModuleX != null
              && flModuleY != null
              && frModuleX != null
              && frModuleY != null
              && blModuleX != null
              && blModuleY != null
              && brModuleX != null
              && brModuleY != null;
      boolean hasBumpers = robotLengthMeters != null && robotWidthMeters != null;

      FieldRequirement mass =
          req(
              "robotMassKg",
              "robotMassKg(double)",
              robotMassKg != null,
              "PathPlanner/Choreo/YAPL dynamics");
      FieldRequirement moi =
          req(
              "robotMoiKgM2",
              "robotMoiKgM2(double)",
              robotMoiKgM2 != null,
              "PathPlanner/Choreo/YAPL yaw dynamics");
      FieldRequirement radius =
          req(
              "driveWheelRadiusMeters",
              "driveWheelRadiusMeters(double)",
              driveWheelRadiusMeters != null,
              "PathPlanner/Choreo/YAPL wheel kinematics");
      FieldRequirement gearing =
          req(
              "driveGearing",
              "driveGearing(double)",
              driveGearing != null,
              "PathPlanner/Choreo/YAPL wheel kinematics");
      FieldRequirement maxDrive =
          req(
              "maxDriveSpeedMps",
              "maxDriveSpeedMps(double)",
              maxDriveSpeedMps != null,
              "PathPlanner RobotConfig & YAPL ceiling");
      FieldRequirement cof =
          req(
              "wheelCof",
              "wheelCof(double)",
              wheelCof != null,
              "PathPlanner/Choreo traction & YAPL coupled accel");
      FieldRequirement motor =
          req(
              "driveMotorType",
              "driveMotorType(String)",
              driveMotorType != null,
              "PathPlanner RobotConfig motor model");
      FieldRequirement current =
          req(
              "driveCurrentLimitAmps",
              "driveCurrentLimitAmps(double)",
              driveCurrentLimitAmps != null,
              "PathPlanner drive current limit");
      FieldRequirement vmax =
          req(
              "motorMaxAngularVelocityRadPerSec",
              "motorMaxAngularVelocityRadPerSec(double)",
              motorMaxAngularVelocityRadPerSec != null,
              "Choreo motor shaft vmax");
      FieldRequirement tmax =
          req(
              "motorMaxTorqueNm",
              "motorMaxTorqueNm(double)",
              motorMaxTorqueNm != null,
              "Choreo motor shaft tmax");
      FieldRequirement modules =
          req(
              "moduleLocations",
              "moduleLocations(...) / symmetricModuleLocations(...)",
              hasModules,
              "PathPlanner/Choreo/YAPL swerve kinematics");
      FieldRequirement bumpers =
          req(
              "bumperSizeMeters",
              "bumperSizeMeters(length, width)",
              hasBumpers,
              "PathPlanner/Choreo/BLine project.json & YAPL inflation");
      FieldRequirement maxVel =
          req(
              "maxLinearVelocityMps",
              "maxLinearVelocityMps(double)",
              maxLinearVelocityMps != null,
              "PathPlanner/BLine/YAPL default max linear velocity");
      FieldRequirement maxAcc =
          req(
              "maxLinearAccelerationMps2",
              "maxLinearAccelerationMps2(double)",
              maxLinearAccelerationMps2 != null,
              "PathPlanner/BLine/YAPL default max linear accel");
      FieldRequirement maxAngVel =
          req(
              "maxAngularVelocityRadPerSec",
              "maxAngularVelocityRadPerSec(double)",
              maxAngularVelocityRadPerSec != null,
              "PathPlanner/BLine/YAPL max angular velocity");
      FieldRequirement maxAngAcc =
          req(
              "maxAngularAccelerationRadPerSec2",
              "maxAngularAccelerationRadPerSec2(double)",
              maxAngularAccelerationRadPerSec2 != null,
              "PathPlanner/BLine/YAPL max angular accel");

      FieldRequirement optBumperOff =
          req(
              "bumperOffsetMeters",
              "bumperOffsetMeters(x, y)",
              bumperOffsetXMeters != null && bumperOffsetYMeters != null,
              "asymmetric bumper inflation & Choreo front/back offsets");
      FieldRequirement optVoltage =
          req(
              "nominalVoltage",
              "nominalVoltage(double)",
              nominalVoltage != null,
              "PathPlanner defaultNominalVoltage (defaults to 12.0 V)");
      FieldRequirement optEndTol =
          req(
              "endTranslationToleranceMeters",
              "endTranslationToleranceMeters(double)",
              endTranslationToleranceMeters != null,
              "BLine/YAPL endpoint translation tolerance (0.03 m)");
      FieldRequirement optRotTol =
          req(
              "endRotationToleranceRad",
              "endRotationToleranceRad(double)",
              endRotationToleranceRad != null,
              "BLine/YAPL endpoint rotation tolerance (2 deg)");
      FieldRequirement optHandoff =
          req(
              "intermediateHandoffRadiusMeters",
              "intermediateHandoffRadiusMeters(double)",
              intermediateHandoffRadiusMeters != null,
              "BLine/YAPL intermediate handoff radius (0.45 m)");
      FieldRequirement optTransPid =
          req(
              "translationPid",
              "translationPid(kP, kI, kD)",
              translationPid != null,
              "runtime translation controller gains");
      FieldRequirement optRotPid =
          req(
              "rotationPid",
              "rotationPid(kP, kI, kD)",
              rotationPid != null,
              "runtime heading controller gains");
      FieldRequirement optCrossPid =
          req(
              "crossTrackPid",
              "crossTrackPid(kP, kI, kD)",
              crossTrackPid != null,
              "BLine/YAPL cross-track lateral correction gains");

      List<FieldRequirement> allReq =
          List.of(
              mass, moi, radius, gearing, maxDrive, cof, motor, current, vmax, tmax, modules,
              bumpers, maxVel, maxAcc, maxAngVel, maxAngAcc);
      List<FieldRequirement> allMissing = missingOf(allReq);

      Map<YaplLibraryConfig.Target, ToolReadiness> readiness =
          new EnumMap<>(YaplLibraryConfig.Target.class);
      readiness.put(
          YaplLibraryConfig.Target.PATHPLANNER,
          buildReadiness(
              YaplLibraryConfig.Target.PATHPLANNER,
              List.of(
                  mass, moi, radius, gearing, maxDrive, cof, motor, current, modules, bumpers,
                  maxVel, maxAcc, maxAngVel, maxAngAcc),
              List.of(optBumperOff, optVoltage, optTransPid, optRotPid)));
      readiness.put(
          YaplLibraryConfig.Target.BLINE,
          buildReadiness(
              YaplLibraryConfig.Target.BLINE,
              List.of(maxVel, maxAcc, maxAngVel, maxAngAcc, bumpers),
              List.of(optEndTol, optRotTol, optHandoff, optTransPid, optRotPid, optCrossPid)));
      readiness.put(
          YaplLibraryConfig.Target.CHOREO,
          buildReadiness(
              YaplLibraryConfig.Target.CHOREO,
              List.of(mass, moi, radius, gearing, cof, vmax, tmax, modules, bumpers),
              List.of(optBumperOff, optTransPid, optRotPid)));
      readiness.put(
          YaplLibraryConfig.Target.YAPL,
          buildReadiness(
              YaplLibraryConfig.Target.YAPL,
              List.of(
                  mass, moi, radius, gearing, maxDrive, cof, modules, bumpers, maxVel, maxAcc,
                  maxAngVel, maxAngAcc),
              List.of(
                  optBumperOff,
                  optVoltage,
                  optEndTol,
                  optRotTol,
                  optHandoff,
                  optTransPid,
                  optRotPid,
                  optCrossPid)));

      return new ConfigCompletenessReport(
          source, List.copyOf(importedFields), allMissing, readiness);
    }

    /**
     * Builds an immutable {@link YaplUniversalConfig}, throwing an {@link IllegalStateException}
     * listing every missing required field if any are unset.
     */
    public YaplUniversalConfig build() {
      ConfigCompletenessReport report = inspectCompleteness();
      if (!report.isComplete()) {
        throw new IllegalStateException(
            "Cannot build YaplUniversalConfig with missing required fields:\n"
                + report.formatSummary());
      }

      YaplMotionProfile motion =
          new YaplMotionProfile(
              maxLinearVelocityMps,
              maxLinearAccelerationMps2,
              maxAngularVelocityRadPerSec,
              maxAngularAccelerationRadPerSec2,
              nominalVoltage != null ? nominalVoltage : YaplMotionProfile.DEFAULT_NOMINAL_VOLTAGE,
              endTranslationToleranceMeters != null
                  ? endTranslationToleranceMeters
                  : YaplMotionProfile.DEFAULT_END_TRANSLATION_TOLERANCE_METERS,
              endRotationToleranceRad != null
                  ? endRotationToleranceRad
                  : YaplMotionProfile.DEFAULT_END_ROTATION_TOLERANCE_RAD,
              intermediateHandoffRadiusMeters != null
                  ? intermediateHandoffRadiusMeters
                  : YaplMotionProfile.DEFAULT_INTERMEDIATE_HANDOFF_RADIUS_METERS);

      YaplRobotPhysicalSpec phys =
          new YaplRobotPhysicalSpec(
              holonomicMode,
              robotMassKg,
              robotMoiKgM2,
              driveWheelRadiusMeters,
              driveGearing,
              maxDriveSpeedMps,
              wheelCof,
              driveMotorType,
              driveCurrentLimitAmps,
              motorMaxAngularVelocityRadPerSec,
              motorMaxTorqueNm,
              flModuleX,
              flModuleY,
              frModuleX,
              frModuleY,
              blModuleX,
              blModuleY,
              brModuleX,
              brModuleY,
              robotLengthMeters,
              robotWidthMeters,
              bumperOffsetXMeters != null ? bumperOffsetXMeters : 0.0,
              bumperOffsetYMeters != null ? bumperOffsetYMeters : 0.0,
              motion.maxAngularVelocityDegPerSec(),
              motion.maxAngularAccelerationDegPerSec2());

      return new YaplUniversalConfig(
          source,
          phys,
          motion,
          translationPid != null ? translationPid : YaplPidGains.ZERO,
          rotationPid != null ? rotationPid : YaplPidGains.ZERO,
          crossTrackPid != null ? crossTrackPid : YaplPidGains.ZERO,
          overrides);
    }

    // Package-private importer hooks that record automatic provenance.

    void markImported(String fieldName, boolean holonomic) {
      this.holonomicMode = holonomic;
      this.importedFields.add(fieldName);
    }

    void importRobotMassKg(double value) {
      this.robotMassKg = value;
      this.importedFields.add("robotMassKg");
    }

    void importDriveWheelRadiusMeters(double value) {
      this.driveWheelRadiusMeters = value;
      this.importedFields.add("driveWheelRadiusMeters");
    }

    void importDriveGearing(double value) {
      this.driveGearing = value;
      this.importedFields.add("driveGearing");
    }

    void importMaxDriveSpeedMps(double value) {
      this.maxDriveSpeedMps = value;
      this.importedFields.add("maxDriveSpeedMps");
    }

    void importWheelCof(double value) {
      this.wheelCof = value;
      this.importedFields.add("wheelCof");
    }

    void importDriveMotorType(String motorType) {
      this.driveMotorType = motorType;
      this.importedFields.add("driveMotorType");
    }

    void importDriveCurrentLimitAmps(double value) {
      this.driveCurrentLimitAmps = value;
      this.importedFields.add("driveCurrentLimitAmps");
    }

    void importNominalVoltage(double value) {
      this.nominalVoltage = value;
      this.importedFields.add("nominalVoltage");
    }

    void importModuleLocations(
        double flX,
        double flY,
        double frX,
        double frY,
        double blX,
        double blY,
        double brX,
        double brY) {
      moduleLocations(flX, flY, frX, frY, blX, blY, brX, brY);
      this.importedFields.add("moduleLocations");
    }

    void importTranslationPid(YaplPidGains gains) {
      this.translationPid = gains;
      this.importedFields.add("translationPid");
    }

    void importRotationPid(YaplPidGains gains) {
      this.rotationPid = gains;
      this.importedFields.add("rotationPid");
    }

    private static FieldRequirement req(
        String name, String method, boolean present, String capabilityNote) {
      return new FieldRequirement(name, method, present, capabilityNote);
    }

    private static List<FieldRequirement> missingOf(List<FieldRequirement> list) {
      List<FieldRequirement> out = new ArrayList<>();
      for (FieldRequirement r : list) {
        if (!r.present()) {
          out.add(r);
        }
      }
      return out;
    }

    private static ToolReadiness buildReadiness(
        YaplLibraryConfig.Target target,
        List<FieldRequirement> required,
        List<FieldRequirement> optional) {
      List<FieldRequirement> missReq = missingOf(required);
      List<FieldRequirement> missOpt = missingOf(optional);
      return new ToolReadiness(target, missReq.isEmpty(), missReq, missOpt);
    }
  }
}
