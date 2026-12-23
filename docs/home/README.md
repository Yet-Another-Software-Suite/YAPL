# YAPL

YAPL (Yet Another Pathing Library) drives an FRC swerve robot to a place on the field. It plans a path around walls, follows it, and lines up at the end. It is written in Java for WPILib 2027 and the SystemCore.

## Start here

* **New to YAPL:** [install it](../documentation/tutorials/install-yapl.md), then build [your first auto path](../documentation/tutorials/first-auto-path/README.md). You only need a computer.
* **Want to draw paths:** [use YAPL Studio](../documentation/how-to/use-yapl-studio.md) in your browser.
* **Already have paths:** [import them](../documentation/how-to/import-external-paths.md) from PathPlanner, Choreo or BLine.
* **Looking for a method:** open the [API reference](../api-reference/README.md).
* **Updating YAPL:** read the [changelog](../changelog/README.md).

## How it fits together

<figure><img src=".gitbook/assets/yapl-motion-pipeline.svg" alt="How YAPL fits together. A goal pose goes into MotionController, which uses a NavGrid map and pathfinder to plan, a follower to drive the path, and an obstacle filter. Field-relative speeds go out through DriveInterface to your swerve drive, and the drive sends its pose back."><figcaption><p>You supply the goal, the map and the drivetrain. YAPL does the part in between.</p></figcaption></figure>

* **Any swerve drive:** YAMS, YAGSL, CTRE or your own code.
* **Commands v3 or v2:** install the one your robot uses.
* **Live values:** watch the path in AdvantageScope, and tune it while it drives.

{% hint style="info" %}
YAPL measures poses from the Blue corner of the field, as in the 2026 game. That changes when the 2027 game is released. See [WPILib 2027 coordinate system](../documentation/understanding/coordinate-systems-2027.md).
{% endhint %}
