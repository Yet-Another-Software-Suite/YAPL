---
icon: download
---

# Install YAPL

**Goal:** Add YAPL `v2027.0.0-alpha1` to your WPILib `2027.0.0-alpha-8` (Java 25) robot project.

## Split artifacts: pick only what you need

YAPL follows the YASS split-module convention so you never pull Commands v2 into a Commands v3 project (or vice versa):

| Vendordep / Artifact | Use when… |
| --- | --- |
| `yapl-core` | Always required. Contains `YaplMotionController`, `NavGrid`, `BitSetThetaStarPathfinder`, `PolylineFollower`, `PolarDriveToPose`, `CbfObstacleFilter`, `ExternalTrajectoryAdapters`, and `YaplTelemetry`. |
| `yapl-commands3` | You are writing a **WPILib 2027 Commands v3** robot (`Mechanism.run(...)` with `.whenCanceled(...)` safety). |
| `yapl-commands2` | You are running **WPILib Commands v2** (`Subsystem` / `Command`). |

{% stepper %}
{% step %}
### Copy the vendordep JSON into `vendordeps/`

Grab `yapl_core.json` (plus `yapl_commands3.json` or `yapl_commands2.json`) from the [YAPL GitHub repository](https://github.com/HolyArtist31656/YAPL) and drop them into your project's `vendordeps/` folder.
{% endstep %}

{% step %}
### Verify `mavenLocal()` if testing a local build

If you built YAPL locally with `.\gradlew publishToMavenLocal`, make sure `repositories { mavenLocal() }` is enabled in your robot project's `build.gradle`.
{% endstep %}

{% step %}
### Run a quick Gradle build check

```powershell
.\gradlew.bat build test
```
{% endstep %}
{% endstepper %}

{% hint style="warning" %}
**WPILib 2027 Alpha-8 Note:** GradleRIO `2027.0.0-alpha-8` expects `"wpilibYear": "2027_alpha7"` inside vendordep JSON files. YAPL's vendordeps already set this for you, do not hand-edit it to `2027_alpha8`.
{% endhint %}
