---
description: Go from zero to a working, simulated autonomous path with YAPL in four steps.
icon: route
---

# Your First Auto Path

By the end of this tutorial, your swerve robot will plan around a field obstacle, cruise smoothly to a scoring pose, automatically flip for the Red alliance, and stream live telemetry into AdvantageScope, all in both simulation and real life with the exact same code.

<figure><img src="../../.gitbook/assets/yapl-tratio-and-thetastar.png" alt="BitSet Theta* line-of-sight pathfinding and PolylineFollower t-ratio handoff"><figcaption><p>What you will build: smooth any-angle routing around obstacles paired with cross-track error correction.</p></figcaption></figure>

## The four steps

| Step | What you will do |
| --- | --- |
| [Step 1: Wire Your DriveInterface](step-1-drive-interface.md) | Connect YAPL to your existing swerve subsystem in 5 lines of Java. |
| [Step 2: Build the NavGrid & Controller](step-2-controller-and-navgrid.md) | Define field obstacles, motion constraints, and warm up the pathfinder. |
| [Step 3: Bind Commands (v3 & v2)](step-3-commands-and-buttons.md) | Trigger `pathfindToPose(...)` and `driveToPose(...)` safely from buttons or auto routines. |
| [Step 4: Simulate & View in AdvantageScope](step-4-simulate-and-advantagescope.md) | Run the robot in desktop simulation and inspect live struct telemetry. |

{% hint style="info" %}
**Before you start:** You should know basic Java (classes, methods, and lambdas) and have a WPILib 2027 robot project. If you are new to command-based programming, read the [WPILib Command-Based Programming guide](https://docs.wpilib.org/en/stable/docs/software/commandbased/index.html) first.
{% endhint %}
