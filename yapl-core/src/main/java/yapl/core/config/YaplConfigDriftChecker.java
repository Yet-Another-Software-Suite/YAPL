// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.stream.Stream;

/**
 * Verifies and auto-fixes PathPlanner ({@code pathplanner/settings.json}), BLine ({@code
 * autos/config.json} and {@code autos/project.json}), and Choreo ({@code choreo/*.chor}) GUI deploy
 * files against a {@link YaplRobotPhysicalSpec} or {@link YaplUniversalConfig}.
 */
public final class YaplConfigDriftChecker {

  /** Immutable summary of a configuration drift check. */
  public record DriftReport(boolean inSync, List<String> violations) {
    public DriftReport {
      violations = List.copyOf(Objects.requireNonNull(violations, "violations"));
      if (inSync && !violations.isEmpty()) {
        throw new IllegalArgumentException("inSync cannot be true when violations are present");
      }
      if (!inSync && violations.isEmpty()) {
        throw new IllegalArgumentException(
            "inSync cannot be false without at least one violation");
      }
    }

    /** Formats all violations into a human-readable multi-line report. */
    public String formatSummary() {
      if (inSync) {
        return "YAPL config sync OK (0 violations).";
      }
      StringBuilder sb = new StringBuilder("YAPL config drift detected:\n");
      for (String v : violations) {
        sb.append(" - ").append(v).append('\n');
      }
      return sb.toString();
    }
  }

  private YaplConfigDriftChecker() {}

  /** Verifies optional PathPlanner and Choreo files against a physical spec. */
  public static DriftReport verifyFiles(
      YaplRobotPhysicalSpec spec, Path pathPlannerSettingsPath, Path choreoFilePath)
      throws IOException {
    Objects.requireNonNull(spec, "spec must not be null");
    List<String> violations = new ArrayList<>();
    if (pathPlannerSettingsPath != null) {
      checkPathPlannerFile(spec, pathPlannerSettingsPath, violations);
    }
    if (choreoFilePath != null) {
      checkChoreoFile(spec, choreoFilePath, violations);
    }
    return new DriftReport(violations.isEmpty(), violations);
  }

  /** Scans {@code deployDir} and checks PathPlanner and Choreo files against {@code spec}. */
  public static DriftReport verifyDeployDirectory(YaplRobotPhysicalSpec spec, Path deployDir)
      throws IOException {
    Objects.requireNonNull(spec, "spec must not be null");
    Objects.requireNonNull(deployDir, "deployDir must not be null");
    List<String> violations = new ArrayList<>();

    Path settingsPath = deployDir.resolve("pathplanner").resolve("settings.json");
    if (Files.isRegularFile(settingsPath)) {
      checkPathPlannerFile(spec, settingsPath, violations);
    }

    for (Path chor : listChoreoFiles(deployDir)) {
      checkChoreoFile(spec, chor, violations);
    }

    return new DriftReport(violations.isEmpty(), violations);
  }

  /**
   * Scans {@code deployDir} and checks all present PathPlanner ({@code pathplanner/settings.json}),
   * BLine ({@code autos/config.json} and {@code autos/project.json}), and Choreo ({@code
   * choreo/*.chor}) GUI files against each library's resolved effective config (base plus any
   * per-library {@link YaplConfigOverride}).
   */
  public static DriftReport verifyDeployDirectory(YaplUniversalConfig config, Path deployDir)
      throws IOException {
    Objects.requireNonNull(config, "config must not be null");
    Objects.requireNonNull(deployDir, "deployDir must not be null");
    List<String> violations = new ArrayList<>();

    Path settingsPath = deployDir.resolve("pathplanner").resolve("settings.json");
    if (Files.isRegularFile(settingsPath)) {
      String json = Files.readString(settingsPath, StandardCharsets.UTF_8);
      YaplLibraryConfig ppCfg = config.forPathPlanner();
      for (String m : PathPlannerConfigSync.findSettingsMismatches(json, ppCfg)) {
        violations.add(settingsPath + ": " + m);
      }
    }

    Path blineConfigPath = deployDir.resolve("autos").resolve("config.json");
    if (Files.isRegularFile(blineConfigPath)) {
      String json = Files.readString(blineConfigPath, StandardCharsets.UTF_8);
      for (String m : BLineConfigSync.findConfigMismatches(json, config.forBLine())) {
        violations.add(blineConfigPath + ": " + m);
      }
    }

    Path blineProjectPath = deployDir.resolve("autos").resolve("project.json");
    if (Files.isRegularFile(blineProjectPath)) {
      String json = Files.readString(blineProjectPath, StandardCharsets.UTF_8);
      for (String m : BLineConfigSync.findProjectMismatches(json, config.forBLine())) {
        violations.add(blineProjectPath + ": " + m);
      }
    }

    YaplLibraryConfig choreoCfg = config.forChoreo();
    for (Path chor : listChoreoFiles(deployDir)) {
      String json = Files.readString(chor, StandardCharsets.UTF_8);
      for (String m : ChoreoConfigSync.findChorMismatches(json, choreoCfg)) {
        violations.add(chor + ": " + m);
      }
    }

    return new DriftReport(violations.isEmpty(), violations);
  }

  /**
   * Auto-fixes all present drifted PathPlanner, BLine ({@code config.json} and {@code
   * project.json}), and Choreo GUI files under {@code deployDir} using read-modify-write against
   * each library's resolved effective configuration.
   *
   * @return list of GUI files that were updated on disk
   */
  public static List<Path> syncDeployDirectory(YaplUniversalConfig config, Path deployDir)
      throws IOException {
    Objects.requireNonNull(config, "config must not be null");
    Objects.requireNonNull(deployDir, "deployDir must not be null");
    List<Path> updated = new ArrayList<>();

    Path settingsPath = deployDir.resolve("pathplanner").resolve("settings.json");
    if (Files.isRegularFile(settingsPath)) {
      YaplLibraryConfig ppCfg = config.forPathPlanner();
      String existing = Files.readString(settingsPath, StandardCharsets.UTF_8);
      if (!PathPlannerConfigSync.isSettingsInSync(existing, ppCfg)) {
        PathPlannerConfigSync.syncSettingsFile(settingsPath, ppCfg);
        updated.add(settingsPath);
      }
    }

    Path blineConfigPath = deployDir.resolve("autos").resolve("config.json");
    if (Files.isRegularFile(blineConfigPath)) {
      YaplLibraryConfig blineCfg = config.forBLine();
      String existing = Files.readString(blineConfigPath, StandardCharsets.UTF_8);
      if (!BLineConfigSync.isConfigInSync(existing, blineCfg)) {
        BLineConfigSync.syncConfigFile(blineConfigPath, blineCfg);
        updated.add(blineConfigPath);
      }
    }

    Path blineProjectPath = deployDir.resolve("autos").resolve("project.json");
    if (Files.isRegularFile(blineProjectPath)) {
      YaplLibraryConfig blineCfg = config.forBLine();
      String existing = Files.readString(blineProjectPath, StandardCharsets.UTF_8);
      if (!BLineConfigSync.isProjectInSync(existing, blineCfg)) {
        BLineConfigSync.syncProjectFile(blineProjectPath, blineCfg);
        updated.add(blineProjectPath);
      }
    }

    YaplLibraryConfig choreoCfg = config.forChoreo();
    for (Path chor : listChoreoFiles(deployDir)) {
      String existing = Files.readString(chor, StandardCharsets.UTF_8);
      if (!ChoreoConfigSync.isChorInSync(existing, choreoCfg)) {
        ChoreoConfigSync.syncChorFile(chor, choreoCfg);
        updated.add(chor);
      }
    }

    return updated;
  }

  /** Throws {@link IllegalStateException} if any checked file drifted from {@code spec}. */
  public static void assertFilesInSync(
      YaplRobotPhysicalSpec spec, Path pathPlannerSettingsPath, Path choreoFilePath)
      throws IOException {
    DriftReport report = verifyFiles(spec, pathPlannerSettingsPath, choreoFilePath);
    if (!report.inSync()) {
      throw new IllegalStateException(report.formatSummary());
    }
  }

  /** Throws {@link IllegalStateException} if any GUI file in {@code deployDir} drifted. */
  public static void assertDeployDirectoryInSync(YaplUniversalConfig config, Path deployDir)
      throws IOException {
    DriftReport report = verifyDeployDirectory(config, deployDir);
    if (!report.inSync()) {
      throw new IllegalStateException(report.formatSummary());
    }
  }

  private static List<Path> listChoreoFiles(Path deployDir) throws IOException {
    Path choreoDir = deployDir.resolve("choreo");
    if (!Files.isDirectory(choreoDir)) {
      return List.of();
    }
    try (Stream<Path> stream = Files.list(choreoDir)) {
      return stream
          .filter(Files::isRegularFile)
          .filter(p -> p.getFileName().toString().endsWith(".chor"))
          .sorted()
          .toList();
    }
  }

  private static void checkPathPlannerFile(
      YaplRobotPhysicalSpec spec, Path settingsPath, List<String> violations) throws IOException {
    if (!Files.isRegularFile(settingsPath)) {
      violations.add("Missing PathPlanner settings file: " + settingsPath);
      return;
    }
    String json = Files.readString(settingsPath, StandardCharsets.UTF_8);
    if (!PathPlannerConfigSync.isSettingsInSync(json, spec)) {
      violations.add("PathPlanner settings drifted from shared spec: " + settingsPath);
    }
  }

  private static void checkChoreoFile(
      YaplRobotPhysicalSpec spec, Path chorPath, List<String> violations) throws IOException {
    if (!Files.isRegularFile(chorPath)) {
      violations.add("Missing Choreo config file: " + chorPath);
      return;
    }
    String json = Files.readString(chorPath, StandardCharsets.UTF_8);
    if (!ChoreoConfigSync.isChorInSync(json, spec)) {
      violations.add("Choreo config drifted from shared spec: " + chorPath);
    }
  }
}
