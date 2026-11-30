// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;

class YaplConfigDriftCheckerTest {

  @Test
  void driftReportRejectsInconsistentInvariants() {
    assertThrows(
        IllegalArgumentException.class,
        () -> new YaplConfigDriftChecker.DriftReport(true, List.of("drifted")));
    assertThrows(
        IllegalArgumentException.class,
        () -> new YaplConfigDriftChecker.DriftReport(false, List.of()));
  }

  @Test
  void driftReportFormatsCleanAndDriftedSummaries() {
    var clean = new YaplConfigDriftChecker.DriftReport(true, List.of());
    assertTrue(clean.inSync());
    assertTrue(clean.formatSummary().contains("0 violations"));

    var drifted =
        new YaplConfigDriftChecker.DriftReport(
            false, List.of("PathPlanner settings drifted", "Choreo config drifted"));
    assertFalse(drifted.inSync());
    assertEquals(2, drifted.violations().size());
    assertTrue(drifted.formatSummary().contains("PathPlanner settings drifted"));
    assertTrue(drifted.formatSummary().contains("Choreo config drifted"));
  }

  @Test
  void verifyFilesRejectsNullSpec() {
    assertThrows(
        NullPointerException.class, () -> YaplConfigDriftChecker.verifyFiles(null, null, null));
    assertThrows(
        NullPointerException.class,
        () -> YaplConfigDriftChecker.verifyDeployDirectory((YaplRobotPhysicalSpec) null, null));
  }
}
