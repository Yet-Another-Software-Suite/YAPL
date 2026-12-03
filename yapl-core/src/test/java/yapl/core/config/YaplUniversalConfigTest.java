// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class YaplUniversalConfigTest {

  @Test
  void hardcodedBuilderProducesCompleteConfigAndWritesYaplJson(@TempDir Path tempDir)
      throws IOException {
    YaplUniversalConfig config =
        YaplUniversalConfig.builder()
            .robotMassKg(56.0)
            .robotMoiKgM2(6.2)
            .driveWheelRadiusMeters(0.0508)
            .driveGearing(6.12)
            .maxDriveSpeedMps(4.8)
            .wheelCof(1.2)
            .symmetricModuleLocations(0.28, 0.28)
            .bumperSizeMeters(0.86, 0.86)
            .maxLinearVelocityMps(4.5)
            .maxLinearAccelerationMps2(6.0)
            .maxAngularVelocityDegPerSec(540.0)
            .maxAngularAccelerationDegPerSec2(720.0)
            .translationPid(4.5, 0.0, 0.1)
            .rotationPid(5.0, 0.0, 0.15)
            .build();

    assertEquals(YaplUniversalConfig.ImportSource.HARDCODED, config.source());
    assertEquals(0.86, config.physicalSpec().robotLengthMeters(), 1e-6);
    assertEquals(4.5, config.motionProfile().maxLinearVelocityMps(), 1e-6);

    Path outFile = tempDir.resolve("yapl/yapl_config.json");
    config.writeYaplConfig(outFile);
    String json = Files.readString(outFile);
    assertTrue(json.contains("\"robotLengthMeters\": 0.86"));
    assertTrue(json.contains("\"maxLinearVelocityMps\": 4.5"));
  }

  @Test
  void incompleteBuilderReportsMissingFieldsAndThrowsOnBuild() {
    YaplUniversalConfig.Builder builder = YaplUniversalConfig.builder().robotMassKg(55.0);
    YaplUniversalConfig.ConfigCompletenessReport report = builder.inspectCompleteness();
    assertFalse(report.isComplete());
    assertTrue(report.formatSummary().contains("bumperSizeMeters"));
    assertThrows(IllegalStateException.class, builder::build);
  }
}
