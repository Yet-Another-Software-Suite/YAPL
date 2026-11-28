---
icon: rocket
---

# Why YAPL?

## The problem with brittle time-indexed autos

Most FRC teams start with a time-indexed trajectory follower: *"at t = 1.42 s, the robot must be at (x = 4.1, y = 2.3)."* That works great on an empty practice carpet, until a defender bumps your robot, a wheel slips on a cable protector, or your intake takes 0.4 seconds longer than expected. Once the clock gets ahead of the robot, time-indexed followers either violently lunge forward to catch up or give up completely.

## How YAPL solves it

YAPL replaces fragile clock-chasing with a **pure geometric finite-state machine (`YaplMotionController`)** inspired by BLine-style polyline following, FRC 254/PathPlanner navgrid routing, and FRC 4414's deterministic FSM architecture:

1. **Zero external dependencies:** `yapl-core` depends *only* on WPILib 2027 math and DataLog. It never forces a specific motor controller, swerve library, or command framework.
2. **Any-angle obstacle routing:** `BitSetThetaStarPathfinder` plans smooth line-of-sight paths directly over a bit-packed `NavGrid` that fits in the SystemCore CM5 L1 cache.
3. **BLine-style `t`-ratio polyline following:** `PolylineFollower` progresses along segments based on where your robot *actually is*, never a ticking stopwatch.
4. **Live safety barrier:** `CbfObstacleFilter` smoothly bends your velocity vector around dynamic opponent robots without triggering a full replan stutter.

<figure><img src=".gitbook/assets/yapl-architecture.png" alt="YAPL Pure-FSM Architecture Diagram"><figcaption><p>Every 20 ms tick flows deterministically from your current Pose2d to safe field-relative ChassisVelocities.</p></figcaption></figure>

{% hint style="info" %}
**Using Commands v3 in 2027?** YAPL ships split artifacts (`yapl-core`, `yapl-commands2`, `yapl-commands3`), and `YaplCommands3` wires `.whenCanceled(...)` so your swerve *always* stops cleanly if a command is interrupted mid-continuation.
{% endhint %}
