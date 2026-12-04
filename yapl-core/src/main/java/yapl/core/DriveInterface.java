// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import java.util.Objects;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** Hardware-agnostic swerve/holonomic drivetrain contract plugging into YAMS, YAGSL, or custom swerve. */
public record DriveInterface(
    Supplier<Pose2d> poseSupplier,
    Supplier<ChassisVelocities> fieldSpeedsSupplier,
    Consumer<ChassisVelocities> fieldSpeedsConsumer) {
  public DriveInterface {
    Objects.requireNonNull(poseSupplier, "poseSupplier must not be null");
    Objects.requireNonNull(fieldSpeedsSupplier, "fieldSpeedsSupplier must not be null");
    Objects.requireNonNull(fieldSpeedsConsumer, "fieldSpeedsConsumer must not be null");
  }

  public void stop() {
    fieldSpeedsConsumer.accept(new ChassisVelocities(0.0, 0.0, 0.0));
  }
}
