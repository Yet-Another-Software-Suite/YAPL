# YAPL (Yet Another Pathing Library)

YAPL drives an FRC swerve robot to a place on the field. It plans a path around walls, follows it, and lines up at the end. It is written in Java 25 for WPILib 2027 and the **SystemCore**.

<p align="center"><img src="docs/documentation/.gitbook/assets/yapl-motion-pipeline.svg" alt="How YAPL fits together. A goal pose and a NavGrid map go into MotionController, which plans a route, follows it and filters speeds near other robots. Field-relative speeds go out through DriveInterface to your swerve drive, and the drive sends its pose back." width="800"></p>

## What it does

* **Plans on the robot.** [`BitSetThetaStarPathfinder`](docs/api-reference/java-reference/nav/bitset-theta-star-pathfinder.md) finds a route around the walls on your [`NavGrid`](docs/api-reference/java-reference/nav/nav-grid.md) map.
* **Works with your drivetrain.** YAMS, YAGSL, CTRE or your own swerve code, through a three-method [`DriveInterface`](docs/api-reference/java-reference/core/drive-interface.md).
* **Helps around other robots.** Safety filters slow or steer the robot when an opponent is close.
* **Follows paths from other tools.** [`PathImporter`](docs/api-reference/java-reference/trajectory/path-importer.md) reads PathPlanner, Choreo and BLine files.
* **Comes with commands.** For Commands v3 and Commands v2. The robot stops when a path ends or is canceled.
* **Includes a path editor.** [YAPL Studio](studio/README.md) runs in your browser.

## Get started

1. [Install YAPL](docs/documentation/tutorials/install-yapl.md)
2. [Build your first auto path](docs/documentation/tutorials/first-auto-path/README.md), in simulation

## Documentation

* [Tutorials, how-to guides and concepts](docs/documentation/README.md)
* [API reference](docs/api-reference/README.md)
* [Changelog](docs/changelog/README.md)

> [!NOTE]
> YAPL measures poses from the center of the field, like WPILib 2027. `+X` points toward the Blue wall. Path files from 2026 tools are converted when you load them. See [WPILib 2027 coordinate system](docs/documentation/understanding/coordinate-systems-2027.md).

## Work on YAPL

```sh
./gradlew spotlessCheck build test javadoc
sh scripts/check-docs-and-vendordep.sh
```

Read [CONTRIBUTING.md](CONTRIBUTING.md) first. YAPL is licensed under [LGPL-3.0-or-later](LICENSE.txt).
