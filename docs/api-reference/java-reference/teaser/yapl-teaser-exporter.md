# YaplTeaserExporter

**Package:** `yapl.core.teaser`\
**Javadoc:** [`YaplTeaserExporter`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/teaser/YaplTeaserExporter.html)

Saves one robot run as a folder of files. An offline renderer can replay them in MuJoCo and draw the planned path as a ribbon.

## Capture the showcase scene

From the YAPL folder:

```sh
./gradlew runTeaserScenarios
```

This writes `build/teaser-captures/yapl_pathing_braking/`. A robot follows an [`AutoPath`](../trajectory/auto-path.md) with four corners and turns while it drives. [`MotionController`](../core/motion-controller.md) does the driving. Only the drivetrain is simulated. Each run gives the same files on the same machine.

## states.bin

Little-endian, without padding. The format is the same as in YAPS captures. The header has 32 bytes:

* **Byte 0:** the ASCII letters `YAPS`.
* **Byte 4:** `uint32` version, `1`.
* **Byte 8:** `uint32` `nq`, `7`.
* **Byte 12:** `uint32` `nv`, `6`.
* **Byte 16:** `uint32` frame count. It stays `0` until the capture is closed.
* **Byte 20:** `float64` frames per second, `60.0`.
* **Byte 28:** `uint32` reserved, `0`.

Each frame then has 64 bytes, 8 `float64` values: time in seconds and the root pose `x, y, z, qw, qx, qy, qz`. Positions are in meters, in the [`CENTER_RED`](../core/field-coordinate-system.md) field coordinates. `z` is the floor under the robot, so it is always `0` in this scene.

## planned_path.json

A JSON array with one object per planned sample:

* **`t`**: time in seconds. The robot can run a little behind the plan.
* **`x`**, **`y`**, **`headingRad`**: planned pose.
* **`vx`**, **`vy`**, **`omega`**: planned field-relative velocities, in `m/s` and `rad/s`.
* **`brakingZone`**: `true` where the plan slows down for a corner or the goal.

## telemetry.jsonl

One JSON object per line and frame:

* **`frame`**, **`t`**: frame number from `0`, and time in seconds.
* **`event`**: `"corner_brake"` or `"goal_brake"` in the one frame where the robot enters a braking zone. `null` in all other frames.
* **`metrics.speedMps`**: speed of the robot.
* **`metrics.crossTrackErrorM`**: distance from the robot to the planned path, never negative.
* **`metrics.headingErrorRad`**: target heading minus robot heading.
* **`metrics.lookaheadX`**, **`metrics.lookaheadY`**: the point of the path that the controller steers at in this frame.

## Methods

* **`YaplTeaserExporter(Path directory, List<PlannedPoint> plannedPath)`**: Creates the folder and writes `planned_path.json`. It replaces an earlier capture.
* **`writeFrame(double timestampSeconds, double[] rootPose, Event event, Metrics metrics)`**: Adds one frame. Throws `IllegalArgumentException` if the time does not grow, a value is not finite, or the quaternion does not have length 1.
* **`frameCount()`** (`int`): Frames written so far.
* **`close()`**: Finishes the files and writes the frame count. Use try-with-resources.
