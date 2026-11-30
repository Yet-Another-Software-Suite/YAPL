// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class YaplUnifiedSetupTest {

  @Test
  void unifiedSetupSharesOneSwerveBindingAcrossAllFourTools() {
    YaplUnifiedSetup.SwerveBinding binding =
        new YaplUnifiedSetup.SwerveBinding(
            Pose2d::new,
            pose -> {},
            () -> new ChassisVelocities(0, 0, 0),
            speeds -> {},
            () -> false);

    List<String> configured = new ArrayList<>();
    YaplUnifiedSetup setup =
        new YaplUnifiedSetup(binding, (YaplRobotPhysicalSpec) null)
            .configurePathPlanner(s -> configured.add("PathPlanner"))
            .configureBLine(s -> configured.add("BLine"))
            .configureChoreo(s -> configured.add("Choreo"))
            .configureYapl(s -> configured.add("YAPL"));

    assertEquals(List.of("PathPlanner", "BLine", "Choreo", "YAPL"), configured);
    assertEquals(binding, setup.swerve());
  }

  @Test
  void syncAndVerifyFailFastWhenPhysicalSpecIsNull() {
    YaplUnifiedSetup.SwerveBinding binding =
        new YaplUnifiedSetup.SwerveBinding(
            Pose2d::new,
            pose -> {},
            () -> new ChassisVelocities(0, 0, 0),
            speeds -> {},
            () -> false);
    YaplUnifiedSetup setup = new YaplUnifiedSetup(binding, (YaplRobotPhysicalSpec) null);
    assertThrows(IllegalStateException.class, () -> setup.syncDeployConfigs(Path.of(".")));
    assertThrows(IllegalStateException.class, () -> setup.verifyDeployConfigs(Path.of(".")));
    assertTrue(setup.swerve().poseSupplier().get() != null);
  }
}
