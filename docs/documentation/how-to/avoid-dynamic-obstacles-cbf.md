---
icon: shield-halved
description: Keep clear of other robots while YAPL drives.
---

# How do I avoid dynamic opponents with CBF?

A [`NavGrid`](load-navgrid-json.md) knows about walls, but not about other robots. If your robot can see opponents, such as with a camera, you can pass their positions to YAPL.

There are three tools:

* **An obstacle filter**, for any robot near your path. It is built into [`MotionController`](../../api-reference/java-reference/core/motion-controller.md).
* **A filter for moving robots**, for your own drive code. It uses the opponent's speed as well.
* **Marking a parked robot on the map**, so the next path goes around it.

**CBF** stands for control barrier function. It is a rule that removes the part of a speed that points into an obstacle.

<figure><img src="../.gitbook/assets/yapl-cbf-obstacle-avoidance.png" alt="A robot heading past a round obstacle. The part of its speed pointing at the obstacle is removed, so it slides along the edge."><figcaption><p>The filter removes only the part of the speed that points at the obstacle.</p></figcaption></figure>

## The complete file

```java
package first.robot;

import java.util.ArrayList;
import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.MotionController;
import yapl.core.nav.BoundedPathCache;
import yapl.core.nav.DisabledRobotObstaclePromoter;
import yapl.core.nav.NavGrid;
import yapl.core.safety.AttcCbfSafetyFilter;
import yapl.core.safety.AttcCbfSafetyFilter.AdversarialObstacle;
import yapl.core.safety.CbfObstacleFilter.CircularObstacle;

public final class OpponentAvoidance {
  // Placeholders: measure your own robot.
  private static final double ROBOT_RADIUS_METERS = 0.45;
  private static final double CLEARANCE_METERS = 0.95;

  private final MotionController controller;
  private final NavGrid navGrid;
  private final DisabledRobotObstaclePromoter promoter =
      new DisabledRobotObstaclePromoter(ROBOT_RADIUS_METERS, 0.10);
  private final AttcCbfSafetyFilter movingFilter = AttcCbfSafetyFilter.softYieldDefaults(4.5);

  public OpponentAvoidance(MotionController controller, NavGrid navGrid) {
    this.controller = controller;
    this.navGrid = navGrid;
  }

  /** Call once per loop with the opponents your vision sees. */
  public void updateOpponents(List<Translation2d> opponents) {
    List<CircularObstacle> circles = new ArrayList<>();
    for (Translation2d opponent : opponents) {
      circles.add(new CircularObstacle(opponent, CLEARANCE_METERS));
    }
    controller.setDynamicObstacles(circles);
  }

  /** Filters your own drive code's field-relative velocities around one moving opponent. */
  public ChassisVelocities avoidMoving(
      Pose2d robotPose,
      ChassisVelocities desired,
      Translation2d opponent,
      double opponentVx,
      double opponentVy) {
    var obstacle =
        new AdversarialObstacle(opponent, opponentVx, opponentVy, CLEARANCE_METERS, 3.0, 0.10);
    return movingFilter.filter(robotPose.getTranslation(), desired, List.of(obstacle));
  }

  /** Adds a parked robot to the NavGrid. The next path you start goes around it. */
  public void markParked(String robotId, Translation2d position) {
    promoter.promote(robotId, position, ROBOT_RADIUS_METERS);
    restamp();
  }

  /** Removes a robot that started moving again. */
  public void markMoving(String robotId) {
    promoter.demote(robotId);
    restamp();
  }

  private void restamp() {
    navGrid.clearDynamicObstacles();
    promoter.stampIntoNavGrid(navGrid);
  }
}
```

{% stepper %}
{% step %}
### Pass in the opponents you can see

Call `updateOpponents(...)` once per loop, before the scheduler runs. Give it positions in meters on the field.

`CLEARANCE_METERS` is the closest the two robot centers may get: your radius, plus theirs, plus a small gap.

**Check it:** in simulation, put an opponent about 0.3 m to one side of the path. Your robot moves around it and still arrives.
{% endstep %}

{% step %}
### Mark a parked robot on the map

The filter can't get past a robot that sits exactly on the path. There is no "side" to slide to, so your robot stops in front of it.

When an opponent has not moved for a second or two, call `markParked(...)`. Then start the path again. The controller only plans when a path starts, so the new path goes around.

When the opponent drives away, call `markMoving(...)`.

**Check it:** in simulation, mark a robot in the middle of the path and start again. The new path bends around it.
{% endstep %}

{% step %}
### Filter your own drive code

Skip this unless you write your own speeds, such as in teleop. [`AttcCbfSafetyFilter`](../../api-reference/java-reference/safety/attc-cbf-safety-filter.md) keeps a bigger gap from robots that move fast.

Pass field-relative speeds to `avoidMoving(...)`. The result is field-relative too.

**Check it:** drive toward a simulated opponent. Your robot slows and slides past it.
{% endstep %}
{% endstepper %}

## Choose how early it slows down

`CbfObstacleFilter` takes one number, `alpha`. A **higher** value lets the robot get closer before it slows. At 4.5 m/s, heading straight at an obstacle:

* `1.0` (the default) starts slowing 4.5 m from its edge.
* `2.0` starts at 2.2 m.
* `4.0` starts at 1.1 m.

Try it in simulation before you raise it. Your robot also needs room to brake.

## If it does not work

* **The robot stops in front of an opponent, and the state turns to `STALLED`:** the opponent is right on the path. Mark it as parked and start the path again.
* **The robot still avoids a spot where nobody is:** `clearDynamicObstacles()` must run before you stamp the map again, as in `restamp()` above.
* **The robot stays too far away:** the clearance counts someone's size twice. It is measured center to center.
* **The robot drives the wrong way:** a robot-relative speed got in. See [step 1 of the tutorial](../tutorials/first-auto-path/step-1-drive-interface.md).
