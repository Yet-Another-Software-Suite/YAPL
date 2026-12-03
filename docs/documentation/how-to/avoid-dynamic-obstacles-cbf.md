# Avoid Dynamic Opponents with CBF

Static [`NavGrid`](load-navgrid-json.md) maps protect you from field walls, but during a match opponents and stalled robots move across your lanes. YAPL provides three layered defenses that run at **50 to 250 Hz** with zero third-party dependencies.

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL currently supports both the legacy 2023-2026 `BLUE_WALL` coordinate system (for 2026 REBUILT testing) and the WPILib 2027 SystemCore `CENTER_RED` standard via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## Key terms

* **CBF (Control Barrier Function):** A real-time velocity filter ([`CbfObstacleFilter`](../../api-reference/packages/yapl-core-safety.md)) that projects your desired `ChassisVelocities` onto the closest safe velocity outside an obstacle circle.
* **aTTC-CBF (adversarial Time-to-Collision CBF):** An upgraded filter ([`AttcCbfSafetyFilter`](../../api-reference/packages/yapl-core-safety.md)) that expands a moving opponent's safety bubble along its velocity vector so your robot steers clear early.
* **[`DisabledRobotObstaclePromoter`](../../api-reference/packages/yapl-core-nav.md):** Stamps a confirmed stalled robot into your [`NavGrid`](../../api-reference/packages/yapl-core-nav.md) so [`BitSetThetaStarPathfinder`](../../api-reference/packages/yapl-core-nav.md) routes cleanly around it.
* **Alpha gain (`alpha`):** Controls how firmly the filter slows as you approach the obstacle boundary (`2.0` to `4.0` is a solid starting range).

<figure><img src="../.gitbook/assets/yapl-cbf-obstacle-avoidance.png" alt="Diagram of YAPL CBF obstacle avoidance projecting a desired velocity vector smoothly around a circular robot obstacle"><figcaption><p>Instead of slamming on the brakes, CbfObstacleFilter removes only the inward velocity component pointing into the obstacle so your swerve slides cleanly around it.</p></figcaption></figure>

{% stepper %}
{% step %}
### Feed live opponent circles into `YaplMotionController`

Every 20 ms tick, convert tracked opponent positions into [`CbfObstacleFilter.CircularObstacle`](../../api-reference/packages/yapl-core-safety.md) records and pass them to `controller.setDynamicObstacles(...)`:

```java
import java.util.List;
import org.wpilib.math.geometry.Translation2d;
import yapl.core.YaplMotionController;
import yapl.core.safety.CbfObstacleFilter.CircularObstacle;

// Clearance radius = opponent bumper radius + your bumper radius + safety margin
List<CircularObstacle> liveOpponents =
    List.of(new CircularObstacle(new Translation2d(6.5, 3.25), 0.95));
controller.setDynamicObstacles(liveOpponents);
```

**Check it:** Place a stationary opponent directly on your planned route in simulation. Your robot slides smoothly around the `0.95 m` clearance circle and rejoins the path.
{% endstep %}

{% step %}
### Upgrade to `AttcCbfSafetyFilter` for fast moving defenders

When you have opponent velocity estimates (`vx`, `vy`), filter commanded `ChassisVelocities` through [`AttcCbfSafetyFilter`](../../api-reference/packages/yapl-core-safety.md) so the safety radius grows along the opponent's motion:

```java
import java.util.List;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.safety.AttcCbfSafetyFilter;
import yapl.core.safety.AttcCbfSafetyFilter.AdversarialObstacle;

AttcCbfSafetyFilter attcFilter = new AttcCbfSafetyFilter(3.0, 0.35, 4.5);

ChassisVelocities safe =
    attcFilter.filter(
        currentPose.getTranslation(),
        desiredSpeeds,
        List.of(new AdversarialObstacle(new Translation2d(6.5, 3.25), -1.8, 0.4, 0.95)));
```

**Check it:** Verify `attcFilter.effectiveTubeRadiusMeters(obs)` grows above `0.95 m` when the opponent moves, and that passing `Double.NaN` speeds fails closed to zero velocity.
{% endstep %}

{% step %}
### Promote stalled robots into the `NavGrid`

If an opponent stalls mid-field, promote it with [`DisabledRobotObstaclePromoter`](../../api-reference/packages/yapl-core-nav.md) so global Theta* replans around it instead of pushing against the local CBF bubble:

```java
import org.wpilib.math.geometry.Translation2d;
import yapl.core.nav.DisabledRobotObstaclePromoter;
import yapl.core.nav.NavGrid;

DisabledRobotObstaclePromoter promoter = new DisabledRobotObstaclePromoter(0.45, 0.10);
promoter.promote("opp-254", new Translation2d(6.5, 3.25), 0.45);
promoter.stampIntoNavGrid(navGrid);
```

**Check it:** Call `promoter.demote("opp-254")` and `promoter.stampIntoNavGrid(navGrid)` when the robot moves again and confirm the blocked dynamic cells clear cleanly.
{% endstep %}
{% endstepper %}

## Troubleshooting

* **Robot oscillates in front of a dead robot:** Stamp stalled robots into [`NavGrid`](../../api-reference/packages/yapl-core-nav.md) via [`DisabledRobotObstaclePromoter`](../../api-reference/packages/yapl-core-nav.md) and bump your path cache epoch.
* **Robot stops too far from opponents:** Set `clearanceRadiusMeters` to `selfRadius + opponentRadius + 0.08 m` (do not double-count both radii) and start `alpha` between `2.5` and `3.5`.
* **Robot ignores obstacles during custom trajectory following:** Pass your commanded `ChassisVelocities` through `cbfFilter.filter(...)` or `DynamicPathFollower` before sending them to `driveFieldRelative(...)`.
