---
icon: brain
---

# How the Pure-FSM & Polyline Follower Work

YAPL's `YaplMotionController` moves through four explicit states instead of nesting fragile command decorators:

1. **`PATHFINDING`**: `BitSetThetaStarPathfinder` searches the `NavGrid` using any-angle line-of-sight checks. Unlike plain A* (which produces jagged 45°/90° staircases), Theta* connects visible waypoints directly so the robot drives natural straight lines around corners.
2. **`FOLLOWING`**: `PolylineFollower` projects your robot's current position onto the active segment `(P_i → P_{i+1})`. When the normalized projection `proj` crosses `clamp(1 - r / L, 0, 1)`, it hands off smoothly to the next segment, no circling around missed waypoints!
3. **`APPROACHING`**: Inside `terminalHandoffRadiusMeters`, `PolarDriveToPose` takes over for crisp final X/Y/heading alignment.
4. **`ARRIVED` / `STALLED`**: Once within position & heading tolerances, `isFinished()` becomes `true`. If a defender pins you longer than `stallTimeoutSeconds`, the FSM transitions safely to `STALLED` instead of hanging your autonomous routine forever.

<figure><img src="../.gitbook/assets/yapl-tratio-and-thetastar.png" alt="BitSet Theta* vs A* and PolylineFollower t-ratio handoff"><figcaption><p>Left: Theta* removes grid staircase artifacts. Right: t-ratio handoff smoothly transitions corners while Cross-Track Error (CTE) PID pulls the robot onto the line.</p></figcaption></figure>
