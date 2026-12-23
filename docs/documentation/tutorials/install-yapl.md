---
icon: download
description: Add YAPL to a WPILib 2027 robot project and check that it builds.
---

# Install YAPL

This page adds YAPL to a **WPILib 2027** Java project for the SystemCore. It takes about ten minutes.

## Before you start

You need:

* WPILib `2027.0.0-alpha-8`, which comes with Java 25.
* A robot project made from the **Command v3 Robot** template. The Commands v2 template works too.
* Git, to download YAPL.

Three words you will see:

* **Vendordep:** a small JSON file in your project's `vendordeps/` folder. It tells the build which library to add.
* **Commands v3:** WPILib's 2027 command framework. Commands v2 is the older one, with `SubsystemBase`.
* **Terminal:** the command window inside VS Code. Open it with **Terminal -> New Terminal**.

YAPL has one vendordep for each command framework. Install only one of them.

<figure><img src="../.gitbook/assets/yapl-vendordep-modules.svg" alt="Your robot project installs either yapl_commands3.json or yapl_commands2.json, never both. Each one brings in yapl-core by itself."><figcaption><p>Pick the file that matches your robot's command framework. Both bring in yapl-core for you.</p></figcaption></figure>

{% stepper %}
{% step %}
### Check that your project builds

In your robot project's terminal, run:

```sh
./gradlew build
```

**Check it:** the last lines say `BUILD SUCCESSFUL`.

If it does not:

* **`Unsupported class file major version 69`:** the project is using an older Java. Open it in the WPILib 2027 version of VS Code.
* **The project asks for a different GradleRIO version:** set the `org.wpilib.GradleRIO` version in `build.gradle` to `2027.0.0-alpha-8`.
{% endstep %}

{% step %}
### Add the YAPL vendordep

{% tabs %}
{% tab title="Build it yourself" %}
This way works without a published release.

1. Download YAPL next to your robot project, not inside it:

   ```sh
   git clone https://github.com/Yet-Another-Software-Suite/YAPL.git
   cd YAPL
   ```

2. Build it and put it in your computer's local library folder:

   ```sh
   ./gradlew publishToMavenLocal vendordepJsons
   ```

3. Copy one file from `YAPL/build/maven/` into your robot project's `vendordeps/` folder:
   * Commands v3: `yapl_commands3.json`
   * Commands v2: `yapl_commands2.json`
4. In your robot project's `build.gradle`, add this block above `dependencies {`:

   ```groovy
   repositories {
       mavenLocal()
   }
   ```

Each computer that builds your robot code needs these steps.
{% endtab %}

{% tab title="Online" %}
1. Open the command palette with <kbd>Ctrl+Shift+P</kbd>.
2. Run **WPILib: Manage Vendor Libraries**, then **Install new libraries (online)**.
3. Paste the address for your command framework:
   * Commands v3: `https://cdn.yassrobotics.com/yapl_commands3.json`
   * Commands v2: `https://cdn.yassrobotics.com/yapl_commands2.json`

If you get a "not found" error, there is no published release at that address yet. Use the **Build it yourself** tab.
{% endtab %}
{% endtabs %}

**Check it:** run `./gradlew build` in your robot project again. It still says `BUILD SUCCESSFUL`.

If it does not:

* **`Could not resolve yapl:yapl-core`:** the build can't find YAPL. Check that `mavenLocal()` is in `build.gradle`, and that the `publishToMavenLocal` step finished.
* **`has invalid year`:** the JSON file is from a different WPILib version. Copy it again from `YAPL/build/maven/`.
* **`Conflicting Vendor Dependency`:** check that only one YAPL file is in `vendordeps/`, and that `CommandsV3.json` (or `CommandsV2.json`) is there with it.
{% endstep %}

{% step %}
### Use one YAPL class

Add this line at the start of your `Robot` constructor in `first/robot/Robot.java`:

```java
System.out.println(yapl.core.MotionConstraints.defaultSwerve());
```

Run `./gradlew build` once more.

**Check it:** the build succeeds. When you simulate the robot, the console prints a line starting with `MotionConstraints[maxLinearMps=4.5`. You can then delete the line.

If it does not:

* **`package yapl.core does not exist`:** the vendordep is not in this project. Check that the JSON file is inside `vendordeps/`.
* **VS Code shows red lines, but the build works:** run **Java: Clean Java Language Server Workspace** from the command palette.
{% endstep %}
{% endstepper %}

YAPL is ready. Build something with it in [Your First Auto Path](first-auto-path/README.md).
