// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;
import yapl.core.nav.NavGrid;
import yapl.core.nav.NavGridJsonLoader;

class PathPlannerAndChoreoConfigSyncTest {

  private static YaplRobotPhysicalSpec sampleSpec() {
    return new YaplRobotPhysicalSpec(
        true,
        58.5,
        6.2,
        0.0508,
        6.12,
        4.85,
        1.15,
        "krakenX60FOC",
        60.0,
        502.65,
        7.09,
        0.28,
        0.28,
        0.28,
        -0.28,
        -0.28,
        0.28,
        -0.28,
        -0.28,
        0.90,
        0.86,
        0.02,
        0.0,
        540.0,
        720.0);
  }

  @Test
  void pathPlannerMergePreservesUserFoldersAndDetectsDrift() {
    String existing =
        "{\n"
            + "  \"robotWidth\": 0.50,\n"
            + "  \"pathFolders\": [\"AutoPaths\", \"Defense\"],\n"
            + "  \"autoFolders\": [\"Elims\"],\n"
            + "  \"robotFeatures\": [{\"name\": \"Intake\"}]\n"
            + "}\n";
    YaplRobotPhysicalSpec spec = sampleSpec();
    assertFalse(PathPlannerConfigSync.isSettingsInSync(existing, spec));

    String merged = PathPlannerConfigSync.mergeSettingsJson(existing, spec);
    assertTrue(PathPlannerConfigSync.isSettingsInSync(merged, spec));
    assertTrue(merged.contains("\"pathFolders\""));
    assertTrue(merged.contains("\"AutoPaths\""));
    assertTrue(merged.contains("\"autoFolders\""));
    assertTrue(merged.contains("\"robotFeatures\""));
    assertTrue(merged.contains("\"robotWidth\": 0.86"));
    assertTrue(merged.contains("\"robotLength\": 0.9"));
    assertTrue(merged.contains("\"driveMotorType\": \"krakenX60FOC\""));
    assertTrue(merged.contains("\"defaultMaxAngVel\": 540.0"));
  }

  @Test
  void choreoMergeWrapsExprObjectsPreservesVariablesAndUsesHalfBumpers() {
    String existing =
        "{\n"
            + "  \"name\": \"Rebuilt2027\",\n"
            + "  \"version\": 1,\n"
            + "  \"variables\": {\"expressions\": {\"HubX\": {\"exp\": \"4.5 m\", \"val\": 4.5}}},\n"
            + "  \"generationFeatures\": [\"keepout\"]\n"
            + "}\n";
    YaplRobotPhysicalSpec spec = sampleSpec();
    assertFalse(ChoreoConfigSync.isChorInSync(existing, spec));

    String merged = ChoreoConfigSync.mergeChorJson(existing, spec);
    assertTrue(ChoreoConfigSync.isChorInSync(merged, spec));
    assertTrue(merged.contains("\"variables\""));
    assertTrue(merged.contains("\"HubX\""));
    assertTrue(merged.contains("\"generationFeatures\""));
    assertTrue(merged.contains("\"radius\""));
    assertTrue(merged.contains("\"vmax\""));
    assertTrue(merged.contains("\"val\": 0.47"));
    assertTrue(merged.contains("\"val\": 0.43"));
  }

  @Test
  void choreoRejectsAsymmetricDrivetrainAndSpecRejectsUnknownMotor() {
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new YaplRobotPhysicalSpec(
                true,
                55.0,
                5.0,
                0.05,
                6.0,
                4.5,
                1.1,
                "invalidMotor",
                60.0,
                500.0,
                7.0,
                0.28,
                0.28,
                0.28,
                -0.28,
                -0.28,
                0.28,
                -0.28,
                -0.28,
                0.88,
                0.88,
                0.0,
                0.0,
                540.0,
                720.0));

    YaplRobotPhysicalSpec asymmetric =
        new YaplRobotPhysicalSpec(
            true,
            55.0,
            5.0,
            0.05,
            6.0,
            4.5,
            1.1,
            "krakenX60",
            60.0,
            500.0,
            7.0,
            0.28,
            0.28,
            0.30,
            -0.28,
            -0.28,
            0.28,
            -0.28,
            -0.28,
            0.88,
            0.88,
            0.0,
            0.0,
            540.0,
            720.0);
    assertFalse(asymmetric.isLeftRightSymmetric());
    assertThrows(
        IllegalArgumentException.class, () -> ChoreoConfigSync.mergeChorJson(null, asymmetric));
  }

  @Test
  void navGridExportRoundTripsThroughNavGridJsonLoader() {
    NavGrid grid = new NavGrid(4.0, 2.0, 0.5);
    grid.addStaticRect(1.0, 0.5, 2.0, 1.5, 0.0);
    String json = PathPlannerConfigSync.exportNavGridJson(grid);
    NavGrid loaded = NavGridJsonLoader.fromString(json);
    assertEquals(grid.getCols(), loaded.getCols());
    assertEquals(grid.getRows(), loaded.getRows());
    assertTrue(loaded.isStaticBlocked(loaded.worldToCol(1.5), loaded.worldToRow(1.0)));
    assertFalse(loaded.isStaticBlocked(loaded.worldToCol(0.25), loaded.worldToRow(0.25)));
    assertEquals(0.5, loaded.getCellSizeMeters(), 1e-6);
    assertTrue(new Translation2d(1.5, 1.0).getX() > 0.0);
  }
}
