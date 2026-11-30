// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

/**
 * Verifies standalone and imported {@link YaplUniversalConfig} construction (YAGSL 2027/legacy,
 * YAMS Swerve, CTRE TunerConstants), missing-field readiness reporting, per-library override
 * modifiers, and PathPlanner/BLine/Choreo GUI drift verification and auto-fix.
 */
class YaplUniversalConfigAndGuiSyncTest {

  private static YaplUniversalConfig baseHardcodedConfig() {
    return YaplUniversalConfig.builder()
        .robotMassKg(58.0)
        .robotMoiKgM2(6.2)
        .driveWheelRadiusMeters(0.0508)
        .driveGearing(6.12)
        .maxDriveSpeedMps(4.8)
        .wheelCof(1.2)
        .driveMotorType("krakenX60FOC")
        .driveCurrentLimitAmps(60.0)
        .motorMaxAngularVelocityRadPerSec(500.0)
        .motorMaxTorqueNm(7.09)
        .symmetricModuleLocations(0.28, 0.28)
        .bumperSizeMeters(0.88, 0.88)
        .bumperOffsetMeters(0.02, 0.0)
        .maxLinearVelocityMps(4.5)
        .maxLinearAccelerationMps2(10.0)
        .maxAngularVelocityDegPerSec(540.0)
        .maxAngularAccelerationDegPerSec2(720.0)
        .nominalVoltage(12.0)
        .endTranslationToleranceMeters(0.03)
        .endRotationToleranceDeg(2.0)
        .intermediateHandoffRadiusMeters(0.45)
        .translationPid(5.0, 0.0, 0.0)
        .rotationPid(4.0, 0.0, 0.05)
        .crossTrackPid(0.25, 0.0, 0.0)
        .build();
  }

  @Test
  void hardcodedBuilderReportsMissingFieldsAndToolReadinessBeforeBuild() {
    YaplUniversalConfig.Builder partial =
        YaplUniversalConfig.builder()
            .maxLinearVelocityMps(4.0)
            .maxLinearAccelerationMps2(8.0)
            .maxAngularVelocityDegPerSec(540.0)
            .maxAngularAccelerationDegPerSec2(720.0)
            .bumperSizeMeters(0.86, 0.86);

    YaplUniversalConfig.ConfigCompletenessReport report = partial.inspectCompleteness();
    assertFalse(report.isComplete());
    assertTrue(report.isReadyFor(YaplLibraryConfig.Target.BLINE));
    assertFalse(report.isReadyFor(YaplLibraryConfig.Target.PATHPLANNER));
    assertFalse(report.isReadyFor(YaplLibraryConfig.Target.CHOREO));
    assertTrue(report.formatSummary().contains("robotMassKg(double)"));

    IllegalStateException ex = assertThrows(IllegalStateException.class, partial::build);
    assertTrue(ex.getMessage().contains("robotMassKg"));
    assertTrue(ex.getMessage().contains("driveWheelRadiusMeters"));
  }

  @Test
  void yagsl2027ImporterExtractsHardwareAndReportsRemainingMissingFields(@TempDir Path tempDir)
      throws Exception {
    Path swerveDir = tempDir.resolve("swerve");
    Path modulesDir = swerveDir.resolve("modules");
    Files.createDirectories(modulesDir);

    Files.writeString(
        swerveDir.resolve("swervedrive.json"),
        "{\"modules\":[\"frontleft.json\",\"frontright.json\","
            + "\"backleft.json\",\"backright.json\"]}",
        StandardCharsets.UTF_8);
    Files.writeString(
        modulesDir.resolve("physicalproperties.json"),
        """
        {
          "gearing": {
            "drive": { "gearRatio": 6.12, "diameter": 4.0 },
            "angle": { "gearRatio": 21.428 }
          },
          "statorCurrentLimit": { "drive": 60, "angle": 25 }
        }
        """,
        StandardCharsets.UTF_8);
    writeYagslModule(modulesDir.resolve("frontleft.json"), 11.0, 11.0, "krakenx60foc_talonfx");
    writeYagslModule(modulesDir.resolve("frontright.json"), 11.0, -11.0, "krakenx60foc_talonfx");
    writeYagslModule(modulesDir.resolve("backleft.json"), -11.0, 11.0, "krakenx60foc_talonfx");
    writeYagslModule(modulesDir.resolve("backright.json"), -11.0, -11.0, "krakenx60foc_talonfx");

    YaplUniversalConfig.Builder builder = YaplUniversalConfig.builderFromYagsl(swerveDir);
    YaplUniversalConfig.ConfigCompletenessReport before = builder.inspectCompleteness();
    assertEquals(YaplUniversalConfig.ImportSource.YAGSL, before.source());
    assertTrue(before.importedFields().contains("driveWheelRadiusMeters"));
    assertTrue(before.importedFields().contains("driveGearing"));
    assertTrue(before.importedFields().contains("driveCurrentLimitAmps"));
    assertTrue(before.importedFields().contains("driveMotorType"));
    assertTrue(before.importedFields().contains("moduleLocations"));
    assertFalse(before.isComplete());

    YaplUniversalConfig full =
        builder
            .robotMassKg(56.0)
            .robotMoiKgM2(6.0)
            .maxDriveSpeedMps(4.8)
            .wheelCof(1.2)
            .motorMaxAngularVelocityRadPerSec(500.0)
            .motorMaxTorqueNm(7.09)
            .bumperSizeMeters(0.88, 0.88)
            .maxLinearVelocityMps(4.5)
            .maxLinearAccelerationMps2(9.0)
            .maxAngularVelocityDegPerSec(540.0)
            .maxAngularAccelerationDegPerSec2(720.0)
            .build();

    assertEquals(0.0508, full.basePhysicalSpec().driveWheelRadiusMeters(), 1e-6);
    assertEquals(6.12, full.basePhysicalSpec().driveGearing(), 1e-6);
    assertEquals(60.0, full.basePhysicalSpec().driveCurrentLimitAmps(), 1e-6);
    assertEquals("krakenX60FOC", full.basePhysicalSpec().driveMotorType());
    assertEquals(11.0 * 0.0254, full.basePhysicalSpec().flModuleX(), 1e-6);
    assertEquals(-11.0 * 0.0254, full.basePhysicalSpec().brModuleY(), 1e-6);
  }

  @Test
  void yagslLegacySchemaImporterExtractsMassCofVoltageAndHeadingPid(@TempDir Path tempDir)
      throws Exception {
    Path swerveDir = tempDir.resolve("swerve");
    Path modulesDir = swerveDir.resolve("modules");
    Files.createDirectories(modulesDir);

    Files.writeString(
        swerveDir.resolve("swervedrive.json"),
        "{\"maxSpeed\": 4.6, \"modules\":[\"frontleft.json\",\"frontright.json\","
            + "\"backleft.json\",\"backright.json\"]}",
        StandardCharsets.UTF_8);
    Files.writeString(
        modulesDir.resolve("physicalproperties.json"),
        """
        {
          "optimalVoltage": 12.0,
          "robotMass": 125.0,
          "wheelGripCoefficientOfFriction": 1.19,
          "currentLimit": { "drive": 40, "angle": 20 },
          "conversionFactors": { "drive": { "gearRatio": 6.75, "diameter": 4.0 } }
        }
        """,
        StandardCharsets.UTF_8);
    Files.writeString(
        swerveDir.resolve("controllerproperties.json"),
        "{\"heading\": {\"p\": 0.45, \"i\": 0.0, \"d\": 0.02}}",
        StandardCharsets.UTF_8);
    writeYagslModule(modulesDir.resolve("frontleft.json"), 10.5, 10.5, "sparkmax_neo");
    writeYagslModule(modulesDir.resolve("frontright.json"), 10.5, -10.5, "sparkmax_neo");
    writeYagslModule(modulesDir.resolve("backleft.json"), -10.5, 10.5, "sparkmax_neo");
    writeYagslModule(modulesDir.resolve("backright.json"), -10.5, -10.5, "sparkmax_neo");

    YaplUniversalConfig cfg =
        YaplUniversalConfig.builderFromYagsl(swerveDir)
            .robotMoiKgM2(5.8)
            .motorMaxAngularVelocityRadPerSec(475.0)
            .motorMaxTorqueNm(2.6)
            .bumperSizeMeters(0.84, 0.84)
            .maxLinearVelocityMps(4.2)
            .maxLinearAccelerationMps2(8.0)
            .maxAngularVelocityDegPerSec(540.0)
            .maxAngularAccelerationDegPerSec2(720.0)
            .build();

    assertEquals(125.0 * 0.45359237, cfg.basePhysicalSpec().robotMassKg(), 1e-6);
    assertEquals(1.19, cfg.basePhysicalSpec().wheelCof(), 1e-6);
    assertEquals("NEO", cfg.basePhysicalSpec().driveMotorType());
    assertEquals(0.45, cfg.baseRotationPid().kP(), 1e-6);
  }

  @Test
  void yamsAndCtreReflectiveImportersExtractSwerveHardwareCleanly() {
    FakeYamsDriveConfig yamsCfg = new FakeYamsDriveConfig();
    YaplUniversalConfig.Builder yamsBuilder = YaplUniversalConfig.builderFromYams(yamsCfg);
    assertTrue(yamsBuilder.inspectCompleteness().importedFields().contains("moduleLocations"));
    assertTrue(yamsBuilder.inspectCompleteness().importedFields().contains("translationPid"));
    YaplUniversalConfig yamsFull =
        yamsBuilder
            .robotMassKg(55.0)
            .robotMoiKgM2(6.0)
            .wheelCof(1.2)
            .driveMotorType("vortex")
            .motorMaxAngularVelocityRadPerSec(560.0)
            .motorMaxTorqueNm(3.6)
            .bumperSizeMeters(0.86, 0.86)
            .maxLinearVelocityMps(4.4)
            .maxLinearAccelerationMps2(9.0)
            .maxAngularVelocityDegPerSec(540.0)
            .maxAngularAccelerationDegPerSec2(720.0)
            .build();
    assertEquals(0.0508, yamsFull.basePhysicalSpec().driveWheelRadiusMeters(), 1e-6);
    assertEquals(6.12, yamsFull.basePhysicalSpec().driveGearing(), 1e-6);
    assertEquals(5.5, yamsFull.baseTranslationPid().kP(), 1e-6);

    FakeCtreModule fl = new FakeCtreModule(0.27, 0.27);
    FakeCtreModule fr = new FakeCtreModule(0.27, -0.27);
    FakeCtreModule bl = new FakeCtreModule(-0.27, 0.27);
    FakeCtreModule br = new FakeCtreModule(-0.27, -0.27);
    YaplUniversalConfig ctreFull =
        YaplUniversalConfig.builderFromCtre(fl, fr, bl, br)
            .robotMassKg(60.0)
            .robotMoiKgM2(6.5)
            .wheelCof(1.2)
            .driveMotorType("krakenX60FOC")
            .motorMaxAngularVelocityRadPerSec(500.0)
            .motorMaxTorqueNm(7.09)
            .bumperSizeMeters(0.90, 0.90)
            .maxLinearVelocityMps(4.6)
            .maxLinearAccelerationMps2(10.0)
            .maxAngularVelocityDegPerSec(540.0)
            .maxAngularAccelerationDegPerSec2(720.0)
            .build();
    assertEquals(0.27, ctreFull.basePhysicalSpec().flModuleX(), 1e-6);
    assertEquals(0.0508, ctreFull.basePhysicalSpec().driveWheelRadiusMeters(), 1e-6);
    assertEquals(5.9, ctreFull.basePhysicalSpec().driveGearing(), 1e-6);
    assertEquals(120.0, ctreFull.basePhysicalSpec().driveCurrentLimitAmps(), 1e-6);
    assertEquals(4.95, ctreFull.basePhysicalSpec().maxDriveSpeedMps(), 1e-6);
  }

  @Test
  void perLibraryOverridesModifyTargetConfigsAndDriveGuiVerificationAndAutoFix(
      @TempDir Path deployDir) throws Exception {
    YaplUniversalConfig universal =
        baseHardcodedConfig()
            .withPathPlannerOverride(
                YaplConfigOverride.builder()
                    .scaleMaxLinearVelocity(0.8)
                    .maxLinearAccelerationMps2(3.5)
                    .translationPid(6.5, 0.0, 0.1)
                    .build())
            .withBLineOverride(
                YaplConfigOverride.builder()
                    .maxLinearVelocityMps(3.2)
                    .crossTrackPid(0.4, 0.0, 0.0)
                    .build())
            .withChoreoOverride(YaplConfigOverride.builder().robotMassKg(60.5).build());

    // Confirm overrides only affect their respective target.
    assertEquals(3.6, universal.forPathPlanner().motionProfile().maxLinearVelocityMps(), 1e-6);
    assertEquals(3.5, universal.forPathPlanner().motionProfile().maxLinearAccelerationMps2(), 1e-6);
    assertEquals(6.5, universal.forPathPlanner().translationPid().kP(), 1e-6);
    assertEquals(3.2, universal.forBLine().motionProfile().maxLinearVelocityMps(), 1e-6);
    assertEquals(0.4, universal.forBLine().crossTrackPid().kP(), 1e-6);
    assertEquals(60.5, universal.forChoreo().physicalSpec().robotMassKg(), 1e-6);
    assertEquals(4.5, universal.forYapl().motionProfile().maxLinearVelocityMps(), 1e-6);

    // Seed drifted PathPlanner, BLine (config.json + project.json), and Choreo GUI files with
    // user-managed metadata that MUST be preserved during auto-fix.
    Path ppFile = deployDir.resolve("pathplanner").resolve("settings.json");
    Files.createDirectories(ppFile.getParent());
    Files.writeString(
        ppFile,
        """
        {
          "robotMass": 99.0,
          "defaultMaxVel": 9.9,
          "pathFolders": ["ScoreLeft"],
          "autoFolders": ["CompAutos"],
          "robotFeatures": ["elevator"]
        }
        """,
        StandardCharsets.UTF_8);

    Path blineConfig = deployDir.resolve("autos").resolve("config.json");
    Path blineProject = deployDir.resolve("autos").resolve("project.json");
    Files.createDirectories(blineConfig.getParent());
    Files.writeString(
        blineConfig,
        """
        {
          "kinematic_constraints": {
            "default_max_velocity_meters_per_sec": 9.0,
            "default_max_acceleration_meters_per_sec2": 1.0
          }
        }
        """,
        StandardCharsets.UTF_8);
    Files.writeString(
        blineProject,
        """
        {
          "name": "Rebuilt2027",
          "path_groups": ["CenterAuto"],
          "robot": { "robot_length_meters": 0.50, "robot_width_meters": 0.50 }
        }
        """,
        StandardCharsets.UTF_8);

    Path chorFile = deployDir.resolve("choreo").resolve("Rebuilt.chor");
    Files.createDirectories(chorFile.getParent());
    Files.writeString(
        chorFile,
        """
        {
          "name": "Rebuilt",
          "variables": { "poses": {} },
          "config": { "mass": { "exp": "99.0 kg", "val": 99.0 } }
        }
        """,
        StandardCharsets.UTF_8);

    YaplUnifiedSetup.SwerveBinding binding =
        new YaplUnifiedSetup.SwerveBinding(
            Pose2d::new, p -> {}, ChassisVelocities::new, v -> {}, () -> false);
    YaplUnifiedSetup setup = new YaplUnifiedSetup(binding, universal);

    // Verify BiConsumer passes resolved effective config to each tool.
    AtomicReference<YaplLibraryConfig> ppSeen = new AtomicReference<>();
    setup.configurePathPlanner((swerve, cfg) -> ppSeen.set(cfg));
    assertEquals(3.6, ppSeen.get().motionProfile().maxLinearVelocityMps(), 1e-6);

    // 1. Drift check detects all 4 drifted GUI files.
    YaplConfigDriftChecker.DriftReport beforeFix = setup.verifyDeployConfigs(deployDir);
    assertFalse(beforeFix.inSync());
    String summary = beforeFix.formatSummary();
    assertTrue(summary.contains("settings.json"));
    assertTrue(summary.contains("config.json"));
    assertTrue(summary.contains("project.json"));
    assertTrue(summary.contains("Rebuilt.chor"));

    // 2. Auto-fix updates all 4 GUI files in place.
    int updated = setup.syncDeployConfigs(deployDir);
    assertEquals(4, updated);

    // 3. Re-verification passes with 0 violations and preserves user-managed metadata.
    YaplConfigDriftChecker.DriftReport afterFix = setup.verifyDeployConfigs(deployDir);
    assertTrue(afterFix.inSync(), afterFix.formatSummary());
    assertTrue(Files.readString(ppFile).contains("ScoreLeft"));
    assertTrue(Files.readString(ppFile).contains("3.6"));
    assertTrue(Files.readString(blineProject).contains("CenterAuto"));
    assertTrue(Files.readString(blineProject).contains("0.88"));
    assertTrue(Files.readString(chorFile).contains("variables"));
    assertTrue(Files.readString(chorFile).contains("60.5"));

    // 4. Second sync is idempotent (0 files modified).
    assertEquals(0, setup.syncDeployConfigs(deployDir));
  }

  private static void writeYagslModule(Path path, double frontIn, double leftIn, String driveType)
      throws Exception {
    Files.writeString(
        path,
        """
        {
          "location": { "front": %s, "left": %s },
          "drive": { "type": "%s", "id": 1 }
        }
        """
            .formatted(frontIn, leftIn, driveType),
        StandardCharsets.UTF_8);
  }

  /** Stub matching YAMS SwerveDriveConfig public getter signatures. */
  public static final class FakeYamsDriveConfig {
    public Optional<LinearVelocity> getMaximumChassisSpeed() {
      return Optional.of(Units.MetersPerSecond.of(4.7));
    }

    public Optional<PIDController> getTranslationController() {
      return Optional.of(new PIDController(5.5, 0.0, 0.0));
    }

    public Optional<PIDController> getRotationController() {
      return Optional.of(new PIDController(4.2, 0.0, 0.05));
    }

    public List<FakeYamsModuleConfig> getModules() {
      return List.of(
          new FakeYamsModuleConfig(0.28, 0.28),
          new FakeYamsModuleConfig(0.28, -0.28),
          new FakeYamsModuleConfig(-0.28, 0.28),
          new FakeYamsModuleConfig(-0.28, -0.28));
    }
  }

  public static final class FakeYamsModuleConfig {
    private final Translation2d location;

    FakeYamsModuleConfig(double x, double y) {
      this.location = new Translation2d(x, y);
    }

    public Translation2d getLocation() {
      return location;
    }

    public Distance getWheelRadius() {
      return Units.Inches.of(2.0);
    }

    public double getDriveGearing() {
      return 6.12;
    }

    public Current getDriveStatorCurrentLimit() {
      return Units.Amps.of(60.0);
    }
  }

  /** Stub matching CTRE Phoenix 6 SwerveModuleConstants public fields. */
  public static final class FakeCtreModule {
    public final double LocationX;
    public final double LocationY;
    public final double WheelRadius = 0.0508;
    public final double DriveMotorGearRatio = 5.9;
    public final double SlipCurrent = 120.0;
    public final double SpeedAt12Volts = 4.95;

    FakeCtreModule(double x, double y) {
      this.LocationX = x;
      this.LocationY = y;
    }
  }
}
