---
icon: diagram-project
description: What MotionController does between the start of a path and the end.
---

# How the Pure-FSM & Polyline Follower Work

[`MotionController`](../../api-reference/java-reference/core/motion-controller.md) is always in one named state. This kind of design is called a **finite state machine**, or FSM. It makes problems easier to find: the `YAPL/State` value tells you which part of the job the robot is doing.

## The states

<figure><img src="../.gitbook/assets/yapl-motion-states.svg" alt="State diagram. From IDLE, a path goes to FOLLOWING_POLYLINE, then CLOSE_IN_ALIGN, then ARRIVED. An imported path uses FOLLOWING_TRAJECTORY, then ARRIVED. No route gives NO_PATH. No progress gives STALLED."><figcaption><p>A normal path runs down the middle. Canceling returns to IDLE from any state.</p></figcaption></figure>

* **`IDLE`:** nothing to do.
* **`FOLLOWING_POLYLINE`:** driving along the planned route.
* **`CLOSE_IN_ALIGN`:** near the goal, lining up position and heading.
* **`FOLLOWING_TRAJECTORY`:** following an imported path by time.
* **`ARRIVED`:** done.
* **`NO_PATH`:** there is no way to the goal on the map.
* **`STALLED`:** no progress for a while. The default is 5 seconds.

`driveToPose` skips the route and starts in `CLOSE_IN_ALIGN`. The last three states end the command, and the robot stops.

## Planning the route

The planner looks for the shortest way through the open cells of the [`NavGrid`](../../api-reference/java-reference/nav/nav-grid.md). It uses a method called **Theta\***.

A simpler method, A\*, moves from cell to cell, so its paths zigzag. Theta\* also asks "can I go straight from here to there?" When it can, it drops the points in between. The result is a few straight lines, called a **polyline**.

<figure><img src="../.gitbook/assets/yapl-tratio-and-thetastar.png" alt="Left: an A* path that zigzags between grid cells. Right: a Theta* path with a few straight lines, turning a little before each corner."><figcaption><p>Theta* gives fewer, straighter lines than A*.</p></figcaption></figure>

The controller plans once, when the path starts. If the map changes after that, start the path again.

## Following the route

The follower drives along each line and steers back when it drifts off. It starts turning toward the next line shortly before each corner, so it does not stop there. This cuts the corner slightly, which is one reason walls need [inflation](alliance-flipping-and-inflation.md#why-walls-are-inflated).

## Lining up at the goal

When 1 m of the route is left, the controller changes to `CLOSE_IN_ALIGN`. Two details matter here:

* **It measures along the route, not in a straight line.** A goal can be close by, but behind a wall. Measured in a straight line, the robot would turn into the wall too early.
* **It starts from the current speed.** If it started from zero, the robot would brake hard and speed up again.

The robot has arrived once it stays within the position and heading tolerances for a moment. You set those in [`MotionConstraints`](../../api-reference/java-reference/core/motion-constraints.md).

## Imported paths are different

An imported path is a list of poses with times. In `FOLLOWING_TRAJECTORY`, the controller drives toward the pose for the current time. If the robot falls behind, the path slows down, and then waits. Without that, the pose would run ahead and the robot would cut straight across to it, through whatever the path goes around.

When the time is up and the robot is close, a path that ends at rest changes to `CLOSE_IN_ALIGN`. A path that ends at speed is `ARRIVED` right away. If the path waits and the robot gets no closer for `stallTimeoutSeconds`, the state is `STALLED`.
