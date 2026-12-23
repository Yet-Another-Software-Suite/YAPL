# Overview

This is the reference for YAPL's Java classes. Each page covers one class: what it is for, how to create it, and what each method does.

New to YAPL? Start with [Install YAPL](../documentation/tutorials/install-yapl.md) and [Your First Auto Path](../documentation/tutorials/first-auto-path/README.md) instead.

## The classes you will use most

* [MotionController](java-reference/core/motion-controller.md): plans a path and follows it.
* [DriveInterface](java-reference/core/drive-interface.md): connects YAPL to your swerve drive.
* [MotionConstraints](java-reference/core/motion-constraints.md): speed limits and arrival tolerances.
* [PathingCommands](java-reference/commands/pathing-commands.md): ready-made commands for Commands v3 and v2.
* [NavGrid](java-reference/nav/nav-grid.md): the map of the field.

[See every class, sorted by package](java-reference/java.md).

## Modules

* **`yapl-core`** (`yapl.core.*`): planning, control, safety, config and telemetry. It needs no command framework.
* **`yapl-commands3`** (`yapl.commands3`): commands for WPILib Commands v3.
* **`yapl-commands2`** (`yapl.commands2`): commands for WPILib Commands v2.

YAPL targets WPILib 2027 (`2027_alpha7` vendordeps) and Java 25 on the SystemCore.
