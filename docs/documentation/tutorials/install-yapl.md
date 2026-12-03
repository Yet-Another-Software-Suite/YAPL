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

Open your robot project's `build.gradle` and `gradle.properties` and confirm you are targeting **Java 25** and **GradleRIO `2027.0.0-alpha-8`** (which requires `frcYear` / `wpilibYear` set to `"2027_alpha7"` during the alpha toolchain).

**Check it:** Run `./gradlew compileJava` in your project terminal. The build should finish with `BUILD SUCCESSFUL` before you add any vendor libraries.
{% endstep %}

{% step %}
### Add the YAPL dependency

Pick the tab matching your robot's command framework. **Commands v3** is recommended for all new 2027 SystemCore robots.

{% tabs %}
{% tab title="Commands v3 (Recommended)" %}
Add the YASS Maven repository and `yapl-core` + `yapl-commands3` to `build.gradle`:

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
Add the YASS Maven repository and `yapl-core` + `yapl-commands2` to `build.gradle`:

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

Open `src/main/java/first/robot/Robot.java` (or your main robot class) and add a test import for [`yapl.core.YaplMotionController`](../../api-reference/packages/yapl-core.md) and [`yapl.commands3.YaplCommands3`](../../api-reference/packages/yapl-commands3.md).

**Check it:** Confirm VS Code shows zero red underlines and `./gradlew test` passes cleanly.
{% endstep %}
{% endstepper %}

## Troubleshooting

| Symptom | Likely Cause | Fix |
| --- | --- | --- |
| `Could not find yapl:yapl-core:...` | Missing Maven repository URL or typo in version string | Confirm `https://cdn.yassrobotics.com/` (or `mavenLocal()` for local builds) is inside `repositories {}`. |
| Vendordep conflict error between v2 and v3 | Both `yapl-commands2` and `yapl-commands3` are installed | Remove one of the two command modules; only one flavor may be active per robot project. |
| `Unsupported class file major version 69` | Project JDK is older than Java 25 | Set `JavaLanguageVersion.of(25)` in `build.gradle` and install the WPILib 2027 JDK 25 toolchain. |

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
