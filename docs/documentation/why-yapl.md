---
icon: circle-question
description: What YAPL does, and when another tool is a better fit.
---

# Why YAPL?

YAPL plans paths while the robot is running. You give it a goal, and it finds a way there from wherever the robot is. That helps when a match does not go to plan: the robot got bumped, or another robot is parked in the way.

<figure><img src=".gitbook/assets/yapl-motion-pipeline.svg" alt="How YAPL fits together. A goal pose goes into MotionController, which uses a NavGrid map and pathfinder to plan, a follower to drive the path, and an obstacle filter. Field-relative speeds go out through DriveInterface to your swerve drive, and the drive sends its pose back."><figcaption><p>You supply the goal, the map and the drivetrain. YAPL does the part in between.</p></figcaption></figure>

## What you get

* **Paths planned on the robot.** The [pathfinder](../api-reference/java-reference/nav/bitset-theta-star-pathfinder.md) finds a route around the walls on your map each time a path starts.
* **Your own drivetrain.** YAPL works with YAMS, YAGSL, CTRE or custom swerve code. It needs [three methods](../api-reference/java-reference/core/drive-interface.md).
* **Help around other robots.** Filters slow or steer the robot when an opponent gets close. See [what they can and can't do](how-to/avoid-dynamic-obstacles-cbf.md).
* **Paths from other tools.** YAPL reads files from [PathPlanner, Choreo and BLine](how-to/import-external-paths.md).
* **A path editor.** [YAPL Studio](how-to/use-yapl-studio.md) runs in your browser.
* **Commands that clean up.** The robot stops when a path command ends or is canceled, in Commands v3 and v2.

## When to use something else

* **You want the fastest possible fixed path.** Use Choreo to make it. YAPL can follow the result.
* **You need smooth curves.** YAPL plans straight lines and cuts the corners. It doesn't make splines.
* **You have a tank drive.** YAPL needs a drivetrain that can move sideways.

## What is in the box

* **`yapl-core`:** the planning, following and safety code. It doesn't need a command framework.
* **`yapl-commands3`:** commands for WPILib Commands v3.
* **`yapl-commands2`:** the same path commands for Commands v2.
* **`studio/`:** the path editor.
