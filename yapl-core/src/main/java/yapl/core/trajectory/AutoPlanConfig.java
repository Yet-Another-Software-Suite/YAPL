// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import java.util.Objects;
import java.util.function.Consumer;
import yapl.core.MotionConstraints;

/**
 * Immutable fluent configuration for executing an {@link AutoPath} with kinematic constraints,
 * event-trigger callbacks, end-of-path stopping behavior, and optional command naming.
 *
 * @param constraints kinematic limits and tolerances for path tracking
 * @param onEvent callback invoked whenever a {@link yapl.core.events.PathEvent} fires
 * @param stopAtEnd whether to command zero chassis velocity upon normal completion
 * @param commandName optional command name override (blank uses {@code "YAPL Follow <path>"})
 */
public record AutoPlanConfig(
    MotionConstraints constraints,
    Consumer<String> onEvent,
    boolean stopAtEnd,
    String commandName) {

  private static final Consumer<String> NO_OP_EVENT = name -> {};

  public AutoPlanConfig {
    Objects.requireNonNull(constraints, "constraints must not be null");
    Objects.requireNonNull(onEvent, "onEvent must not be null");
    commandName = commandName == null ? "" : commandName;
  }

  /** Returns default auto execution settings (default swerve constraints, no-op event handler). */
  public static AutoPlanConfig defaults() {
    return builder().build();
  }

  /** Starts a fluent builder for {@link AutoPlanConfig}. */
  public static Builder builder() {
    return new Builder();
  }

  /** Fluent builder for {@link AutoPlanConfig}. */
  public static final class Builder {
    private MotionConstraints constraints = MotionConstraints.defaultSwerve();
    private Consumer<String> onEvent = NO_OP_EVENT;
    private boolean stopAtEnd = true;
    private String commandName = "";

    private Builder() {}

    public Builder withConstraints(MotionConstraints constraints) {
      this.constraints = Objects.requireNonNull(constraints, "constraints must not be null");
      return this;
    }

    public Builder withOnEvent(Consumer<String> onEvent) {
      this.onEvent = Objects.requireNonNull(onEvent, "onEvent must not be null");
      return this;
    }

    public Builder withStopAtEnd(boolean stopAtEnd) {
      this.stopAtEnd = stopAtEnd;
      return this;
    }

    public Builder withCommandName(String commandName) {
      this.commandName = commandName == null ? "" : commandName;
      return this;
    }

    public AutoPlanConfig build() {
      return new AutoPlanConfig(constraints, onEvent, stopAtEnd, commandName);
    }
  }
}
