---
icon: download
description: >-
  Install YAPL into a WPILib 2027 Java 25 SystemCore project using Commands v3 (recommended)
  or legacy Commands v2.
---

# Install YAPL

This page walks you through installing YAPL into a **WPILib 2027** (`2027.0.0-alpha-8`) **Java 25** project targeting **SystemCore**.

## Before you start (Key Terms)

* **Vendordep (Vendor Dependency JSON):** A small JSON file in your robot's `vendordeps/` folder that tells Gradle where to download a robotics library.
* **Commands v3 vs. Commands v2:** WPILib 2027 introduces **Commands v3** (coroutine-based commands in `org.wpilib.command3`, no `RobotContainer` required). Legacy projects still use **Commands v2** (`SubsystemBase`).
* **`conflictsWith`:** A safety guard in YAPL's vendordep JSON that prevents installing `yapl-commands3` and `yapl-commands2` in the same project by mistake.

<figure><img src="../.gitbook/assets/yapl-vendordep-split-architecture.png" alt="YAPL split module architecture showing yapl-core with yapl-commands3 and yapl-commands2 as mutually exclusive command packages"><figcaption><p>Choose exactly one command module: yapl-commands3 for WPILib 2027 robots, or yapl-commands2 for legacy projects. Both pull yapl-core automatically.</p></figcaption></figure>

{% stepper %}
{% step %}
### Check your WPILib 2027 project toolchain

Open your robot project's `build.gradle` and `gradle.properties`. Confirm you are targeting **Java 25** and **GradleRIO `2027.0.0-alpha-8`** (which uses `frcYear` / `wpilibYear` set to `"2027_alpha7"` during the alpha toolchain).

**Check it:** Run `./gradlew compileJava` in your project terminal. The build should finish with `BUILD SUCCESSFUL` before you add any vendor libraries.
{% endstep %}

{% step %}
### Install the YAPL vendordep

Pick the tab matching your robot's command framework. **Commands v3** is recommended for all new 2027 SystemCore robots.

{% tabs %}
{% tab title="Commands v3 (Recommended)" %}
In VS Code, open the Command Palette (`Ctrl+Shift+P`), run **WPILib: Manage Vendor Libraries** -> **Install new libraries (online)**, and paste:

```text
https://cdn.yassrobotics.com/yapl_commands3.json
```

Or add the Maven dependency directly in `build.gradle`:

```groovy
repositories {
  mavenCentral()
  maven {
    name = 'YASS'
    url = uri('https://cdn.yassrobotics.com/')
  }
}

dependencies {
  implementation "yapl:yapl-core:2027.0.0-alpha8"
  implementation "yapl:yapl-commands3:2027.0.0-alpha8"
}
```
{% endtab %}

{% tab title="Commands v2 (Legacy)" %}
In VS Code, open the Command Palette (`Ctrl+Shift+P`), run **WPILib: Manage Vendor Libraries** -> **Install new libraries (online)**, and paste:

```text
https://cdn.yassrobotics.com/yapl_commands2.json
```

Or add the Maven dependency directly in `build.gradle`:

```groovy
repositories {
  mavenCentral()
  maven {
    name = 'YASS'
    url = uri('https://cdn.yassrobotics.com/')
  }
}

dependencies {
  implementation "yapl:yapl-core:2027.0.0-alpha8"
  implementation "yapl:yapl-commands2:2027.0.0-alpha8"
}
```
{% endtab %}
{% endtabs %}

**Check it:** Run `./gradlew compileJava --refresh-dependencies`. Confirm Gradle resolves `yapl-core` and your chosen command module without errors.
{% endstep %}

{% step %}
### Verify imports in your editor

Open `src/main/java/first/robot/Robot.java` (or your main robot class) and add a test import for [`MotionController`](../../api-reference/java-reference/core/motion-controller.md) and [`PathingCommands`](../../api-reference/java-reference/commands/pathing-commands.md).

**Check it:** Confirm VS Code shows zero red underlines and `./gradlew test` passes cleanly.
{% endstep %}
{% endstepper %}

## Troubleshooting

* **`Could not find yapl:yapl-core:...`**: Check that `https://cdn.yassrobotics.com/` (or `mavenLocal()` for local builds) is inside `repositories {}`, and verify the version string.
* **Vendordep conflict error between v2 and v3**: Remove one of `yapl_commands2.json` or `yapl_commands3.json` from `vendordeps/`. Only one command flavor may be active per robot project.
* **`Unsupported class file major version 69`**: Set `JavaLanguageVersion.of(25)` in `build.gradle` and install the WPILib 2027 JDK 25 toolchain.

> **WPILib 2027 Coordinate System Transition:** YAPL retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `AutoPath`, and YAPL Studio) will move exclusively to the WPILib 2027 SystemCore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue).
