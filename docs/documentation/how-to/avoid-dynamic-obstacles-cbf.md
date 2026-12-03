---
icon: shield-halved
description: >-
  Deflect smoothly around moving opponents and stalled robots using CbfObstacleFilter,
  AttcCbfSafetyFilter, and DisabledRobotObstaclePromoter.
---

# How do I avoid dynamic opponents with CBF?

Static [`NavGrid`](load-navgrid-json.md) maps protect you from field walls, but during a real match opponents and disabled robots move across your lanes. YAPL provides three layered defenses that work at **50 to 250 Hz** with zero third-party dependencies.

## Key Terms on This Page

* **CBF (Control Barrier Function):** A real-time velocity filter ([`CbfObstacleFilter`](../../api-reference/packages/yapl-core-safety.md)) that projects your desired `ChassisVelocities` onto the closest safe velocity that cannot penetrate an obstacle circle.
* **aTTC-CBF (adversarial Time-to-Collision CBF):** An upgraded filter ([`AttcCbfSafetyFilter`](../../api-reference/packages/yapl-core-safety.md)) that expands a moving opponent's safety bubble into a **velocity-bounded reachability tube** so your robot steers clear before an aggressive defender arrives.
* **[`DisabledRobotObstaclePromoter`](../../api-reference/packages/yapl-core-nav.md):** Promotes a robot confirmed stalled/disabled into a temporary dynamic obstacle stamped straight into your [`NavGrid`](../../api-reference/packages/yapl-core-nav.md) so [`BitSetThetaStarPathfinder`](../../api-reference/packages/yapl-core-nav.md) routes completely around it.
* **Alpha gain (`alpha`):** How firmly the CBF filter slows down as you approach the obstacle boundary (higher values allow closer approaches; `2.0` to `4.0` is a good starting range).

<figure><img src="../.gitbook/assets/yapl-cbf-obstacle-avoidance.png" alt="Diagram of YAPL CBF obstacle avoidance projecting a desired velocity vector smoothly around a circular robot obstacle"><figcaption><p>Instead of slamming on the brakes, CbfObstacleFilter removes only the inward velocity component pointing into the obstacle so your swerve slides cleanly around it.</p></figcaption></figure>

{% stepper %}
{% step %}
### Feed live opponent circles into `YaplMotionController`

Every 20 ms tick, convert tracked opponent positions (from vision or LiDAR) into [`CbfObstacleFilter.CircularObstacle`](../../api-reference/packages/yapl-core-safety.md) records and pass them to `controller.setDynamicObstacles(...)`:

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

**Check it:** Place a stationary opponent directly on your planned polyline in simulation. Your robot slides smoothly around the `0.95 m` clearance circle and rejoins the path toward the goal.
{% endstep %}

{% step %}
### Upgrade to `AttcCbfSafetyFilter` for fast moving defenders

When you have opponent velocity estimates (`vx`, `vy`), filter commanded `ChassisVelocities` through [`AttcCbfSafetyFilter`](../../api-reference/packages/yapl-core-safety.md) so the safety radius automatically grows along the opponent's motion:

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

**Check it:** Verify `attcFilter.effectiveTubeRadiusMeters(obs)` grows above `0.95 m` when the opponent is moving and that passing `Double.NaN` speeds fails closed to zero velocity.
{% endstep %}

{% step %}
### Promote stalled robots into the `NavGrid`

If a robot stalls mid-field (for example detected by YAECE's `DisabledRobotDetector`), promote it with [`DisabledRobotObstaclePromoter`](../../api-reference/packages/yapl-core-nav.md) so global Theta* replans around it instead of repeatedly pushing into the CBF bubble:

```java
import org.wpilib.math.geometry.Translation2d;
import yapl.core.nav.DisabledRobotObstaclePromoter;
import yapl.core.nav.NavGrid;

DisabledRobotObstaclePromoter promoter = new DisabledRobotObstaclePromoter(0.45, 0.10);
promoter.promote("opp-254", new Translation2d(6.5, 3.25), 0.45);
promoter.stampIntoNavGrid(navGrid);
```

**Check it:** Call `promoter.demote("opp-254")` and `promoter.stampIntoNavGrid(navGrid)` when the robot starts moving again and confirm the blocked dynamic cells clear cleanly.
{% endstep %}
{% endstepper %}

## Troubleshooting

| Symptom | Likely Cause | Fix |
| --- | --- | --- |
| Robot gets stuck oscillating in front of a dead robot | Only CBF is active (local filter) without global [`NavGrid`](../../api-reference/packages/yapl-core-nav.md) replanning | Stamp stalled robots into [`NavGrid`](../../api-reference/packages/yapl-core-nav.md) via [`DisabledRobotObstaclePromoter`](../../api-reference/packages/yapl-core-nav.md) and bump your path cache epoch. |
| Robot stops too far away from opponents | `clearanceRadiusMeters` double-counted both bumper radii twice or `alpha` is too small | Set clearance to `selfRadius + opponentRadius + 0.08 m` and start `alpha` at `2.5` to `3.5`. |
| Robot ignores obstacles in Hybrid mode | Forgot to pass external path generators/external polyline planners/external trajectory generators speeds through `cbfFilter.filter(...)` | Wrap your `driveRobotRelative` consumer as shown in [How do I import exported paths into YAPL?](import-external-paths.md). |

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
