---
icon: rocket
description: Drive a simulated swerve robot around a wall in four steps.
---

# Your First Auto Path

In this tutorial, a simulated swerve robot drives itself around a wall and stops at a goal. You then see how to swap in your real drivetrain.

You don't need a robot, or a finished swerve drive. Step 1 gives you a small pretend one.

<figure><img src="../../.gitbook/assets/yapl-first-path-steps.svg" alt="The four steps in order. Step 1: DriveInterface, tell YAPL how to drive. Step 2: NavGrid and MotionController, map the field and plan. Step 3: command and op mode, start the path. Step 4: simulate, watch it and tune it."><figcaption><p>Each step ends with a check, so you know it works before you go on.</p></figcaption></figure>

## Before you start

* Install YAPL in a **Command v3 Robot** project: [Install YAPL](../install-yapl.md).
* Install [AdvantageScope](https://docs.advantagescope.org/), the program that shows your robot on a field. It comes with WPILib.
* Know how to make a new Java file and run `./gradlew build`.

## Words you will use

* **Pose:** where the robot is (`x` and `y`, in meters) and which way it faces.
* [**`DriveInterface`**](../../../api-reference/java-reference/core/drive-interface.md): the link between YAPL and your drivetrain.
* [**`NavGrid`**](../../../api-reference/java-reference/nav/nav-grid.md): a map of the field, cut into small squares. Each square is open or blocked.
* [**`MotionController`**](../../../api-reference/java-reference/core/motion-controller.md): the class that plans a path and works out how fast to drive.
* **Command:** a robot action you can start and stop, such as "drive to the goal".
* **Op mode:** a program you pick on the Driver Station before you enable the robot.

## The four steps

1. [Wire your DriveInterface](step-1-drive-interface.md): tell YAPL where the robot is and how to move it.
2. [Build the NavGrid and controller](step-2-controller-and-navgrid.md): put a wall on the map.
3. [Write the command](step-3-commands-and-buttons.md): start the path from an op mode.
4. [Simulate it](step-4-simulate-and-advantagescope.md): watch it drive, tune it, then plan the move to a real robot.

{% hint style="info" %}
Poses here are measured from the center of the field. `+X` points toward the Blue wall, so the Blue half has positive `x`. See [WPILib 2027 coordinate system](../../understanding/coordinate-systems-2027.md).
{% endhint %}
