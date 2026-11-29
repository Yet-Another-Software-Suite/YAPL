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
 * Verifies that PathPlanner ({@code settings.json}) and Choreo ({@code *.chor}) deploy files stay
 * synchronized with the canonical {@link YaplRobotPhysicalSpec}.
 *
 * <p>Intended for CI drift checks (such as {@code ./gradlew checkYaplConfigSync}) and JUnit
 * configuration parity gates.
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

  /**
   * Verifies optional PathPlanner {@code settings.json} and Choreo {@code .chor} files against a
   * canonical physical specification.
   *
   * @param spec canonical robot physical spec
   * @param pathPlannerSettingsPath path to {@code settings.json}, or {@code null} to skip
   * @param choreoFilePath path to {@code .chor}, or {@code null} to skip
   * @return immutable {@link DriftReport}
   * @throws IOException if an existing file cannot be read
   */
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

  /**
   * Scans a standard WPILib {@code src/main/deploy} directory for {@code pathplanner/settings.json}
   * and any {@code choreo/*.chor} files and checks each present file for drift.
   *
   * @param spec canonical robot physical spec
   * @param deployDir path to the robot {@code deploy} directory
   * @return immutable {@link DriftReport}
   * @throws IOException if directory traversal or file reading fails
   */
  public static DriftReport verifyDeployDirectory(YaplRobotPhysicalSpec spec, Path deployDir)
      throws IOException {
    Objects.requireNonNull(spec, "spec must not be null");
    Objects.requireNonNull(deployDir, "deployDir must not be null");
    List<String> violations = new ArrayList<>();

    Path settingsPath = deployDir.resolve("pathplanner").resolve("settings.json");
    if (Files.isRegularFile(settingsPath)) {
      checkPathPlannerFile(spec, settingsPath, violations);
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
        checkChoreoFile(spec, chor, violations);
      }
    }

    return new DriftReport(violations.isEmpty(), violations);
  }

  /**
   * Throws an {@link IllegalStateException} with a formatted violation list if any checked file
   * drifted from {@code spec}.
   */
  public static void assertFilesInSync(
      YaplRobotPhysicalSpec spec, Path pathPlannerSettingsPath, Path choreoFilePath)
      throws IOException {
    DriftReport report = verifyFiles(spec, pathPlannerSettingsPath, choreoFilePath);
    if (!report.inSync()) {
      throw new IllegalStateException(report.formatSummary());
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
      violations.add("PathPlanner settings drifted from canonical spec: " + settingsPath);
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
      violations.add("Choreo config drifted from canonical spec: " + chorPath);
    }
  }
}
