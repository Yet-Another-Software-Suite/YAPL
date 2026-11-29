---
icon: shield-halved
---

# How do I avoid dynamic opponents with CBF?

**Goal:** Keep your robot from plowing into a defending robot that steps into your path mid-auto, without stopping to recompute the whole path.

<figure><img src="../.gitbook/assets/yapl-cbf-obstacle-avoidance.png" alt="CbfObstacleFilter deflecting a nominal path around a dynamic opponent robot"><figcaption><p>CbfObstacleFilter leaves your velocity untouched until you approach the clearance boundary, then smoothly bends around the obstacle.</p></figcaption></figure>

{% stepper %}
{% step %}
### Feed live opponent positions each 20 ms loop

Convert tracked opponent poses (for example, from **YAECE** `FieldWorldModel` or vision) into `CbfObstacleFilter.CircularObstacle` entries:

```java
import java.util.List;
import org.wpilib.math.geometry.Translation2d;
import yapl.core.safety.CbfObstacleFilter.CircularObstacle;

List<CircularObstacle> defenders = List.of(
    new CircularObstacle(new Translation2d(6.0, 2.85), 1.15) // combined bumper radii + margin
);
controller.setDynamicObstacles(defenders);
```
{% endstep %}

{% step %}
### Pick a realistic `clearanceRadiusMeters`

Use `ourBumperHalfDiagonal + opponentBumperHalfDiagonal + 0.15 m`. For two standard 35-inch (~0.89 m) swerve robots, `1.15 m-1.25 m` gives crisp, contact-free detours.
{% endstep %}
{% endstepper %}
