# Avoid Dynamic Opponents with CBF

Static [`NavGrid`](load-navgrid-json.md) maps protect you from field walls, but during a match opponents and stalled robots move across your lanes. YAPL provides three layered defenses that run at **50 to 250 Hz** with zero third-party dependencies.

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL supports legacy `BLUE_WALL` (2026 REBUILT testing) alongside WPILib 2027 SystemCore `CENTER_RED` via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (`NavGrid`, `AllianceFlipper`, `AutoPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## Key terms

* **CBF (Control Barrier Function):** A real-time velocity filter ([`CbfObstacleFilter`](../../api-reference/java-reference/safety/README.md)) that projects your desired field-relative `ChassisVelocities` onto the closest safe velocity outside an obstacle circle.
* **aTTC-CBF (adversarial Time-to-Collision CBF):** An upgraded filter ([`AttcCbfSafetyFilter`](../../api-reference/java-reference/safety/README.md)) that expands an opponent's safety radius using their worst-case acceleration and uncertainty margin so your robot steers clear early.
* **[`DisabledRobotObstaclePromoter`](../../api-reference/java-reference/nav/README.md):** Stamps a confirmed stalled robot into your [`NavGrid`](../../api-reference/java-reference/nav/README.md) so [`BitSetThetaStarPathfinder`](../../api-reference/java-reference/nav/README.md) routes cleanly around it.
* **Alpha gain (`alpha`):** Controls how firmly the filter slows as you approach the obstacle boundary (`2.0` to `4.0` is a solid starting range).

<figure><img src="../.gitbook/assets/yapl-cbf-obstacle-avoidance.png" alt="Diagram of YAPL CBF obstacle avoidance projecting a desired velocity vector smoothly around a circular robot obstacle"><figcaption><p>Instead of slamming on the brakes, CbfObstacleFilter removes only the inward velocity component pointing into the obstacle so your swerve slides cleanly around it.</p></figcaption></figure>

{% stepper %}
{% step %}
### Feed live opponent circles into `MotionController`

Add this fragment inside your 20 ms `periodic()` method, converting tracked opponent positions into [`CbfObstacleFilter.CircularObstacle`](../../api-reference/java-reference/safety/README.md) records:

```java
// Fragment inside your 20 ms periodic() method (controller is your MotionController)
List<CbfObstacleFilter.CircularObstacle> liveOpponents =
    List.of(new CbfObstacleFilter.CircularObstacle(new Translation2d(6.5, 3.25), 0.95));
controller.setDynamicObstacles(liveOpponents);
```

**Check it:** Place a stationary opponent directly on your planned route in simulation. Your robot slides smoothly around the `0.95 m` clearance circle and rejoins the path.
{% endstep %}

{% step %}
### Upgrade to `AttcCbfSafetyFilter` for moving defenders

When you track opponent velocities (`vx`, `vy`), filter field-relative `ChassisVelocities` through [`AttcCbfSafetyFilter`](../../api-reference/java-reference/safety/README.md) inside your drive loop:

```java
// Fragment inside your drive loop (currentPose and desiredFieldSpeeds from your swerve drive)
AttcCbfSafetyFilter attcFilter = new AttcCbfSafetyFilter(3.0, 0.35, 4.5);
AttcCbfSafetyFilter.AdversarialObstacle obs =
    new AttcCbfSafetyFilter.AdversarialObstacle(
        new Translation2d(6.5, 3.25), -1.8, 0.4, 0.95, 3.0, 0.10);

ChassisVelocities safeFieldSpeeds =
    attcFilter.filter(currentPose.getTranslation(), desiredFieldSpeeds, List.of(obs));
```

**Check it:** Verify `attcFilter.effectiveTubeRadiusMeters(obs)` is larger than `0.95 m` (expanded by `maxAdversarialAccelMps2` and `uncertaintyMarginMeters`), and that passing `Double.NaN` speeds fails closed to zero velocity.
{% endstep %}

{% step %}
### Promote stalled robots into the `NavGrid`

If an opponent stalls mid-field, stamp it into your [`NavGrid`](../../api-reference/java-reference/nav/README.md) with [`DisabledRobotObstaclePromoter`](../../api-reference/java-reference/nav/README.md) so global Theta* replans around it:

```java
// Fragment when a stalled robot is detected (navGrid is your shared NavGrid)
DisabledRobotObstaclePromoter promoter = new DisabledRobotObstaclePromoter(0.45, 0.10);
promoter.promote("opp-254", new Translation2d(6.5, 3.25), 0.45);
promoter.stampIntoNavGrid(navGrid);
```

**Check it:** Call `promoter.demote("opp-254")` and `promoter.stampIntoNavGrid(navGrid)` when the robot moves again and confirm the blocked dynamic cells clear cleanly.
{% endstep %}
{% endstepper %}

## Troubleshooting

* **Robot oscillates in front of a dead robot:** Stamp stalled robots into [`NavGrid`](../../api-reference/java-reference/nav/README.md) via [`DisabledRobotObstaclePromoter`](../../api-reference/java-reference/nav/README.md) and clear your [`BoundedPathCache`](../../api-reference/java-reference/nav/README.md) so Theta* replans immediately.
* **Robot stops too far from opponents:** Set `baseRadiusMeters` to `selfRadius + opponentRadius + 0.08 m` (don't double-count both radii) and start `alpha` between `2.5` and `3.5`.
* **Robot drives in circles when filtering custom trajectories:** `AttcCbfSafetyFilter.filter(...)` returns **field-relative** `ChassisVelocities`; convert to robot-relative via `ChassisVelocities.fromFieldRelativeSpeeds(...)` before passing to your swerve `DriveInterface`.
