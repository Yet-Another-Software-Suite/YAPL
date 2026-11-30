// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Objects;
import java.util.function.BiConsumer;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.Supplier;
import java.util.stream.Stream;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Unified swerve and configuration setup helper so teams define their drivetrain callbacks and
 * {@link YaplUniversalConfig} (or {@link YaplRobotPhysicalSpec}) once, apply per-library overrides,
 * wire PathPlanner, BLine, Choreo, and YAPL, and verify or auto-fix GUI deploy files without adding
 * third-party runtime dependencies.
 */
public final class YaplUnifiedSetup {

  /** Shared drivetrain callbacks reused across PathPlanner, BLine, Choreo, and YAPL. */
  public record SwerveBinding(
      Supplier<Pose2d> poseSupplier,
      Consumer<Pose2d> poseResetter,
      Supplier<ChassisVelocities> robotRelativeSpeedsSupplier,
      Consumer<ChassisVelocities> robotRelativeDriveConsumer,
      BooleanSupplier shouldFlipForRed) {
    public SwerveBinding {
      Objects.requireNonNull(poseSupplier, "poseSupplier must not be null");
      Objects.requireNonNull(poseResetter, "poseResetter must not be null");
      Objects.requireNonNull(
          robotRelativeSpeedsSupplier, "robotRelativeSpeedsSupplier must not be null");
      Objects.requireNonNull(
          robotRelativeDriveConsumer, "robotRelativeDriveConsumer must not be null");
      Objects.requireNonNull(shouldFlipForRed, "shouldFlipForRed must not be null");
    }
  }

  private final SwerveBinding swerve;
  private final YaplRobotPhysicalSpec physicalSpec;
  private final YaplUniversalConfig universalConfig;

  /**
   * Creates a unified setup instance pairing shared swerve callbacks with an optional physical spec
   * (pass {@code null} for {@code physicalSpec} if only using swerve callback binding).
   */
  public YaplUnifiedSetup(SwerveBinding swerve, YaplRobotPhysicalSpec physicalSpec) {
    this.swerve = Objects.requireNonNull(swerve, "swerve must not be null");
    this.physicalSpec = physicalSpec;
    this.universalConfig = null;
  }

  /**
   * Creates a unified setup instance pairing shared swerve callbacks with a {@link
   * YaplUniversalConfig} (including any per-library override modifiers).
   */
  public YaplUnifiedSetup(SwerveBinding swerve, YaplUniversalConfig universalConfig) {
    this.swerve = Objects.requireNonNull(swerve, "swerve must not be null");
    this.universalConfig =
        Objects.requireNonNull(universalConfig, "universalConfig must not be null");
    this.physicalSpec = universalConfig.basePhysicalSpec();
  }

  /** Returns the shared swerve callback bundle. */
  public SwerveBinding swerve() {
    return swerve;
  }

  /** Returns the universal configuration if constructed with one, or {@code null} otherwise. */
  public YaplUniversalConfig universalConfig() {
    return universalConfig;
  }

  /** Applies the shared swerve binding to PathPlanner initialization. */
  public YaplUnifiedSetup configurePathPlanner(Consumer<SwerveBinding> configurer) {
    Objects.requireNonNull(configurer, "configurer must not be null").accept(swerve);
    return this;
  }

  /** Applies the shared swerve binding and resolved PathPlanner config (with overrides). */
  public YaplUnifiedSetup configurePathPlanner(
      BiConsumer<SwerveBinding, YaplLibraryConfig> configurer) {
    Objects.requireNonNull(configurer, "configurer must not be null")
        .accept(swerve, requireUniversal().forPathPlanner());
    return this;
  }

  /** Applies the shared swerve binding to BLine initialization. */
  public YaplUnifiedSetup configureBLine(Consumer<SwerveBinding> configurer) {
    Objects.requireNonNull(configurer, "configurer must not be null").accept(swerve);
    return this;
  }

  /** Applies the shared swerve binding and resolved BLine config (with overrides). */
  public YaplUnifiedSetup configureBLine(BiConsumer<SwerveBinding, YaplLibraryConfig> configurer) {
    Objects.requireNonNull(configurer, "configurer must not be null")
        .accept(swerve, requireUniversal().forBLine());
    return this;
  }

  /** Applies the shared swerve binding to Choreo initialization. */
  public YaplUnifiedSetup configureChoreo(Consumer<SwerveBinding> configurer) {
    Objects.requireNonNull(configurer, "configurer must not be null").accept(swerve);
    return this;
  }

  /** Applies the shared swerve binding and resolved Choreo config (with overrides). */
  public YaplUnifiedSetup configureChoreo(BiConsumer<SwerveBinding, YaplLibraryConfig> configurer) {
    Objects.requireNonNull(configurer, "configurer must not be null")
        .accept(swerve, requireUniversal().forChoreo());
    return this;
  }

  /** Applies the shared swerve binding to YAPL initialization. */
  public YaplUnifiedSetup configureYapl(Consumer<SwerveBinding> configurer) {
    Objects.requireNonNull(configurer, "configurer must not be null").accept(swerve);
    return this;
  }

  /** Applies the shared swerve binding and resolved YAPL config (with overrides). */
  public YaplUnifiedSetup configureYapl(BiConsumer<SwerveBinding, YaplLibraryConfig> configurer) {
    Objects.requireNonNull(configurer, "configurer must not be null")
        .accept(swerve, requireUniversal().forYapl());
    return this;
  }

  /**
   * Syncs (auto-fixes) all present PathPlanner, BLine ({@code config.json} and {@code
   * project.json}), and Choreo files under {@code deployDir}.
   *
   * @param deployDir path to {@code src/main/deploy}
   * @return number of deploy config files updated
   * @throws IOException if file reading or writing fails
   */
  public int syncDeployConfigs(Path deployDir) throws IOException {
    Objects.requireNonNull(deployDir, "deployDir must not be null");
    if (universalConfig != null) {
      return YaplConfigDriftChecker.syncDeployDirectory(universalConfig, deployDir).size();
    }
    if (physicalSpec == null) {
      throw new IllegalStateException("physicalSpec must be set before syncing deploy configs");
    }
    int updated = 0;
    Path settingsPath = deployDir.resolve("pathplanner").resolve("settings.json");
    if (Files.isRegularFile(settingsPath)) {
      PathPlannerConfigSync.syncSettingsFile(settingsPath, physicalSpec);
      updated++;
    }
    Path choreoDir = deployDir.resolve("choreo");
    if (Files.isDirectory(choreoDir)) {
      List<Path> chorFiles;
      try (Stream<Path> stream = Files.list(choreoDir)) {
        chorFiles =
            stream
                .filter(Files::isRegularFile)
                .filter(p -> p.getFileName().toString().endsWith(".chor"))
                .sorted()
                .toList();
      }
      for (Path chor : chorFiles) {
        ChoreoConfigSync.syncChorFile(chor, physicalSpec);
        updated++;
      }
    }
    return updated;
  }

  /** Verifies that all present deploy configs under {@code deployDir} match the shared config. */
  public YaplConfigDriftChecker.DriftReport verifyDeployConfigs(Path deployDir) throws IOException {
    Objects.requireNonNull(deployDir, "deployDir must not be null");
    if (universalConfig != null) {
      return YaplConfigDriftChecker.verifyDeployDirectory(universalConfig, deployDir);
    }
    if (physicalSpec == null) {
      throw new IllegalStateException("physicalSpec must be set before verifying deploy configs");
    }
    return YaplConfigDriftChecker.verifyDeployDirectory(physicalSpec, deployDir);
  }

  private YaplUniversalConfig requireUniversal() {
    if (universalConfig == null) {
      throw new IllegalStateException(
          "Construct YaplUnifiedSetup with YaplUniversalConfig for resolved library configs");
    }
    return universalConfig;
  }
}
