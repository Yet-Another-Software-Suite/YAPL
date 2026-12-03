// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;

/**
 * Single source of truth for a team's drivetrain geometry, motion limits, and controller gains in
 * standalone YAPL.
 *
 * <p>Teams can either declare everything directly in Java via {@link #builder()} or pull existing
 * hardware values from their swerve drive configuration via {@link #builderFromYagsl(Path)}, {@link
 * #builderFromYams(Object)}, or {@link #builderFromCtre(Object, Object, Object, Object)}, then
 * export {@code src/main/deploy/yapl/yapl_config.json} for YAPL Studio via {@link
 * #writeYaplConfig(Path)}.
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
   * and which YAPL capability uses it.
   */
  public record FieldRequirement(
      String fieldName, String builderMethod, boolean present, String capabilityNote) {
    public FieldRequirement {
      Objects.requireNonNull(fieldName, "fieldName must not be null");
      Objects.requireNonNull(builderMethod, "builderMethod must not be null");
      Objects.requireNonNull(capabilityNote, "capabilityNote must not be null");
    }
  }

  /**
   * Structured completeness report produced by {@link Builder#inspectCompleteness()} showing what
   * was imported automatically and what is still missing for YAPL.
   */
  public record ConfigCompletenessReport(
      ImportSource source,
      List<String> importedFields,
      List<FieldRequirement> allMissingRequired,
      List<FieldRequirement> missingOptional) {

    public ConfigCompletenessReport {
      Objects.requireNonNull(source, "source must not be null");
      importedFields = List.copyOf(Objects.requireNonNull(importedFields, "importedFields"));
      allMissingRequired =
          List.copyOf(Objects.requireNonNull(allMissingRequired, "allMissingRequired"));
      missingOptional =
          List.copyOf(Objects.requireNonNull(missingOptional, "missingOptional"));
    }

    /** Returns true when all required YAPL configuration fields are present. */
    public boolean isComplete() {
      return allMissingRequired.isEmpty();
    }

    /** Formats a human-readable checklist of imported fields and missing requirements. */
    public String formatSummary() {
      StringBuilder sb = new StringBuilder();
      sb.append("YAPL Config Completeness (source=").append(source).append(")\n");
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
      return sb.toString();
    }
  }

  private final ImportSource source;
  private final YaplRobotPhysicalSpec physicalSpec;
  private final YaplMotionProfile motionProfile;
  private final YaplPidGains translationPid;
  private final YaplPidGains rotationPid;
  private final YaplPidGains crossTrackPid;

  private YaplUniversalConfig(
      ImportSource source,
      YaplRobotPhysicalSpec physicalSpec,
      YaplMotionProfile motionProfile,
      YaplPidGains translationPid,
      YaplPidGains rotationPid,
      YaplPidGains crossTrackPid) {
    this.source = Objects.requireNonNull(source, "source");
    this.physicalSpec = Objects.requireNonNull(physicalSpec, "physicalSpec");
    this.motionProfile = Objects.requireNonNull(motionProfile, "motionProfile");
    this.translationPid = Objects.requireNonNull(translationPid, "translationPid");
    this.rotationPid = Objects.requireNonNull(rotationPid, "rotationPid");
    this.crossTrackPid = Objects.requireNonNull(crossTrackPid, "crossTrackPid");
  }

  /** Starts a fresh hardcoded {@link Builder}. */
  public static Builder builder() {
    return new Builder(ImportSource.HARDCODED);
  }

  /** Starts a {@link Builder} pre-populated from a YAGSL {@code deploy/swerve/} directory. */
  public static Builder builderFromYagsl(Path swerveDir) throws IOException {
    Builder builder = new Builder(ImportSource.YAGSL);
    return YagslConfigImporter.importInto(swerveDir, builder);
  }

  /** Starts a {@link Builder} pre-populated from a YAMS {@code SwerveDriveConfiguration}. */
  public static Builder builderFromYams(Object yamsSwerveDriveConfig) {
    Builder builder = new Builder(ImportSource.YAMS);
    return YamsSwerveConfigImporter.importInto(yamsSwerveDriveConfig, builder);
  }

  /** Starts a {@link Builder} pre-populated from CTRE Phoenix 6 {@code TunerConstants}. */
  public static Builder builderFromCtre(
      Object frontLeftConstants,
      Object frontRightConstants,
      Object backLeftConstants,
      Object backRightConstants) {
    Builder builder = new Builder(ImportSource.CTRE);
    return CtreSwerveConfigImporter.importInto(
        frontLeftConstants, frontRightConstants, backLeftConstants, backRightConstants, builder);
  }

  /** Returns the import source used to construct this config. */
  public ImportSource source() {
    return source;
  }

  /** Returns the robot physical specification. */
  public YaplRobotPhysicalSpec physicalSpec() {
    return physicalSpec;
  }

  /** Alias for {@link #physicalSpec()}. */
  public YaplRobotPhysicalSpec basePhysicalSpec() {
    return physicalSpec;
  }

  /** Returns the default motion constraints and tolerances. */
  public YaplMotionProfile motionProfile() {
    return motionProfile;
  }

  /** Alias for {@link #motionProfile()}. */
  public YaplMotionProfile baseMotionProfile() {
    return motionProfile;
  }

  /** Returns the translation PID gains. */
  public YaplPidGains translationPid() {
    return translationPid;
  }

  /** Alias for {@link #translationPid()}. */
  public YaplPidGains baseTranslationPid() {
    return translationPid;
  }

  /** Returns the rotation PID gains. */
  public YaplPidGains rotationPid() {
    return rotationPid;
  }

  /** Alias for {@link #rotationPid()}. */
  public YaplPidGains baseRotationPid() {
    return rotationPid;
  }

  /** Returns the cross-track PID gains. */
  public YaplPidGains crossTrackPid() {
    return crossTrackPid;
  }

  /** Alias for {@link #crossTrackPid()}. */
  public YaplPidGains baseCrossTrackPid() {
    return crossTrackPid;
  }

  /** Serializes this configuration to YAPL Studio's {@code yapl_config.json} format. */
  public String toYaplConfigJson() {
    Map<String, Object> root = new LinkedHashMap<>();
    root.put("schemaVersion", 1);
    root.put("source", source.name());
    root.put("bumperLengthMeters", physicalSpec.robotLengthMeters());
    root.put("bumperWidthMeters", physicalSpec.robotWidthMeters());
    root.put("robotLengthMeters", physicalSpec.robotLengthMeters());
    root.put("robotWidthMeters", physicalSpec.robotWidthMeters());
    root.put("robotMassKg", physicalSpec.robotMassKg());
    root.put("robotMoiKgM2", physicalSpec.robotMoiKgM2());
    root.put("maxLinearVelocityMps", motionProfile.maxLinearVelocityMps());
    root.put("maxLinearAccelerationMps2", motionProfile.maxLinearAccelerationMps2());
    root.put("maxAngularVelocityRadPerSec", motionProfile.maxAngularVelocityRadPerSec());
    root.put(
        "maxAngularAccelerationRadPerSec2", motionProfile.maxAngularAccelerationRadPerSec2());
    root.put("wheelCof", physicalSpec.wheelCof());
    root.put("driveWheelRadiusMeters", physicalSpec.driveWheelRadiusMeters());
    root.put("driveGearing", physicalSpec.driveGearing());
    return SimpleJsonCodec.toPrettyJson(root);
  }

  /** Writes {@code yapl_config.json} to disk, creating parent directories if needed. */
  public void writeYaplConfig(Path outputPath) throws IOException {
    Objects.requireNonNull(outputPath, "outputPath must not be null");
    if (outputPath.getParent() != null) {
      Files.createDirectories(outputPath.getParent());
    }
    Files.writeString(outputPath, toYaplConfigJson(), StandardCharsets.UTF_8);
  }

  /** Fluent builder for {@link YaplUniversalConfig}. */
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
    private String driveMotorType = "krakenX60";
    private Double driveCurrentLimitAmps = 60.0;
    private Double motorMaxAngularVelocityRadPerSec = 628.3185307;
    private Double motorMaxTorqueNm = 7.09;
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

    private Builder(ImportSource source) {
      this.source = Objects.requireNonNull(source, "source");
    }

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
      this.driveMotorType = Objects.requireNonNull(motorType, "motorType");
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
      this.translationPid = Objects.requireNonNull(gains, "gains");
      return this;
    }

    public Builder translationPid(double kP, double kI, double kD) {
      return translationPid(new YaplPidGains(kP, kI, kD));
    }

    public Builder rotationPid(YaplPidGains gains) {
      this.rotationPid = Objects.requireNonNull(gains, "gains");
      return this;
    }

    public Builder rotationPid(double kP, double kI, double kD) {
      return rotationPid(new YaplPidGains(kP, kI, kD));
    }

    public Builder crossTrackPid(YaplPidGains gains) {
      this.crossTrackPid = Objects.requireNonNull(gains, "gains");
      return this;
    }

    public Builder crossTrackPid(double kP, double kI, double kD) {
      return crossTrackPid(new YaplPidGains(kP, kI, kD));
    }

    /** Inspects which YAPL fields are populated vs. still missing. */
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

      List<FieldRequirement> allReq =
          List.of(
              req("robotMassKg", "robotMassKg(double)", robotMassKg != null, "YAPL dynamics"),
              req(
                  "robotMoiKgM2",
                  "robotMoiKgM2(double)",
                  robotMoiKgM2 != null,
                  "YAPL yaw dynamics"),
              req(
                  "driveWheelRadiusMeters",
                  "driveWheelRadiusMeters(double)",
                  driveWheelRadiusMeters != null,
                  "YAPL wheel kinematics"),
              req(
                  "driveGearing",
                  "driveGearing(double)",
                  driveGearing != null,
                  "YAPL wheel kinematics"),
              req(
                  "maxDriveSpeedMps",
                  "maxDriveSpeedMps(double)",
                  maxDriveSpeedMps != null,
                  "YAPL speed ceiling"),
              req(
                  "wheelCof",
                  "wheelCof(double)",
                  wheelCof != null,
                  "YAPL coupled acceleration traction"),
              req(
                  "moduleLocations",
                  "moduleLocations(...) / symmetricModuleLocations(...)",
                  hasModules,
                  "YAPL swerve kinematics"),
              req(
                  "bumperSizeMeters",
                  "bumperSizeMeters(length, width)",
                  hasBumpers,
                  "YAPL NavGrid obstacle inflation"),
              req(
                  "maxLinearVelocityMps",
                  "maxLinearVelocityMps(double)",
                  maxLinearVelocityMps != null,
                  "YAPL max linear velocity"),
              req(
                  "maxLinearAccelerationMps2",
                  "maxLinearAccelerationMps2(double)",
                  maxLinearAccelerationMps2 != null,
                  "YAPL max linear acceleration"),
              req(
                  "maxAngularVelocityRadPerSec",
                  "maxAngularVelocityRadPerSec(double)",
                  maxAngularVelocityRadPerSec != null,
                  "YAPL max angular velocity"),
              req(
                  "maxAngularAccelerationRadPerSec2",
                  "maxAngularAccelerationRadPerSec2(double)",
                  maxAngularAccelerationRadPerSec2 != null,
                  "YAPL max angular acceleration"));

      List<FieldRequirement> allOpt =
          List.of(
              req(
                  "bumperOffsetMeters",
                  "bumperOffsetMeters(x, y)",
                  bumperOffsetXMeters != null && bumperOffsetYMeters != null,
                  "asymmetric bumper inflation"),
              req(
                  "nominalVoltage",
                  "nominalVoltage(double)",
                  nominalVoltage != null,
                  "nominal voltage (defaults to 12.0 V)"),
              req(
                  "endTranslationToleranceMeters",
                  "endTranslationToleranceMeters(double)",
                  endTranslationToleranceMeters != null,
                  "endpoint translation tolerance (0.03 m)"),
              req(
                  "endRotationToleranceRad",
                  "endRotationToleranceRad(double)",
                  endRotationToleranceRad != null,
                  "endpoint rotation tolerance (2 deg)"),
              req(
                  "intermediateHandoffRadiusMeters",
                  "intermediateHandoffRadiusMeters(double)",
                  intermediateHandoffRadiusMeters != null,
                  "intermediate handoff radius (0.45 m)"),
              req(
                  "translationPid",
                  "translationPid(kP, kI, kD)",
                  translationPid != null,
                  "runtime translation controller gains"),
              req(
                  "rotationPid",
                  "rotationPid(kP, kI, kD)",
                  rotationPid != null,
                  "runtime heading controller gains"),
              req(
                  "crossTrackPid",
                  "crossTrackPid(kP, kI, kD)",
                  crossTrackPid != null,
                  "cross-track lateral correction gains"));

      return new ConfigCompletenessReport(
          source, List.copyOf(importedFields), missingOf(allReq), missingOf(allOpt));
    }

    /** Builds an immutable {@link YaplUniversalConfig}, throwing if required fields are unset. */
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
          crossTrackPid != null ? crossTrackPid : YaplPidGains.ZERO);
    }

    // Package-private importer hooks used by YAGSL, YAMS, and CTRE importers.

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
  }
}
