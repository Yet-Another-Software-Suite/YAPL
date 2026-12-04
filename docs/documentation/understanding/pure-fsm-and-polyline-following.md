---
icon: diagram-project
description: >-
  Visual explanation of MotionController's finite state machine, BitSet Theta* line-of-sight
  smoothing, t-ratio waypoint handoffs, and velocity-seeded polar lock-in.
---

# How the Pure-FSM & Polyline Follower Work

Rather than mixing pathfinding, spline sampling, and obstacle avoidance into tangled command groups, YAPL runs one deterministic **FSM** (Finite State Machine) inside [`MotionController`](../../api-reference/java-reference/core/README.md).

## Key Terms on This Page

* **FSM (Finite State Machine):** A controller that is always in exactly one named state (`IDLE`, `FOLLOWING_POLYLINE`, `CLOSE_IN_ALIGN`, `FINISHED`, or `FAULT`), making debugging in AdvantageScope effortless.
* **BitSet Theta\*:** An any-angle grid pathfinder. Unlike standard A* (which zig-zags in 45-degree steps), Theta* runs a line-of-sight check across the [`NavGrid`](../../api-reference/java-reference/nav/README.md) so straight open corridors become single straight legs (while still checking both orthogonal cells on diagonal steps so it never clips a corner).
* **t-ratio handoff:** A progress fraction (`0.0` to `1.0`) along the current leg that starts steering toward the next waypoint slightly early so the robot glides smoothly around corners instead of stopping at every vertex.
* **Polar close-in alignment ([`PolarDriveToPose`](../../api-reference/java-reference/control/README.md)):** Once remaining polyline path distance drops below the handoff radius, YAPL seeds [`PolarDriveToPose`](../../api-reference/java-reference/control/README.md) with the polyline follower's exact last commanded velocity (zero braking jerk!) and locks precisely onto the final `(x, y, heading)`.

<figure><img src="../.gitbook/assets/yapl-fsm-state-transitions.png" alt="State machine diagram of MotionController showing IDLE, FOLLOWING_POLYLINE, CLOSE_IN_ALIGN, FINISHED, and FAULT/CANCELED transitions"><figcaption><p>Every 20 ms tick executes one clean state. Canceling or encountering a completely blocked path transitions immediately to zero velocity.</p></figcaption></figure>

<figure><img src="../.gitbook/assets/yapl-tratio-and-thetastar.png" alt="Visual comparison of jagged A* grid path vs smooth BitSet Theta* line-of-sight polyline with t-ratio corner handoff"><figcaption><p>BitSet Theta* collapses stair-stepped grid cells into clean straight legs, and t-ratio handoffs blend corners without losing speed.</p></figcaption></figure>

## Why Remaining Path Distance Gates the Handoff

YAPL triggers `CLOSE_IN_ALIGN` based on **remaining polyline path distance** (not straight-line Euclidean distance to the goal). That prevents a subtle bug where a robot on the wrong side of a thin field wall switches to straight-line close-in alignment prematurely and drives into the wall.

## Why Velocity Seeding Matters

When [`MotionController`](../../api-reference/java-reference/core/README.md) switches from `FOLLOWING_POLYLINE` to `CLOSE_IN_ALIGN`, it reads `polylineFollower.getLastCommandedVelocities()` and passes it to `closeInAligner.seedVelocity(...)`. Without seeding, the slew-rate limiter would reset to `0.0 m/s` and cause a sharp braking jolt right before the scoring target.

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `AutoPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
