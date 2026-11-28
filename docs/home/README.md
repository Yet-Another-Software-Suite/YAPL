---
description: >-
  Yet Another Pathing Library (YAPL): zero-dependency geometric polyline following,
  BitSet Theta* navgrid pathfinding, and real-time CBF obstacle avoidance for FRC 2027.
layout:
  width: wide
  title:
    visible: false
  description:
    visible: false
  tableOfContents:
    visible: false
  outline:
    visible: false
  pagination:
    visible: false
---

# Yet Another Pathing Library (YAPL)

<h2 align="center"><mark style="color:$primary;">Yet Another Pathing Library (YAPL)</mark></h2>

<p align="center">Give your FRC 2027 swerve robot deterministic pathfinding, smooth BLine-style polyline following, and live dynamic obstacle avoidance, with zero external library lock-in.</p>

<figure><img src=".gitbook/assets/yapl-architecture.png" alt="YAPL pure-FSM architecture from Blue-origin goal through BitSet Theta*, PolylineFollower, PolarDriveToPose, and CbfObstacleFilter to DriveInterface"><figcaption><p>YAPL runs one clean state machine: plan around obstacles, cruise smoothly along the polyline, lock in with polar approach, and clamp velocities safely with CBF.</p></figcaption></figure>

<table data-card-size="large" data-view="cards"><thead><tr><th></th><th></th><th></th><th data-hidden data-card-target data-type="content-ref"></th><th data-hidden data-card-cover data-type="image">Cover image</th></tr></thead><tbody><tr><td><i class="fa-rocket">:rocket:</i></td><td><strong>Start Your First Auto Path</strong></td><td>Go from a fresh WPILib 2027 project to a simulated swerve robot navigating around obstacles in four guided steps.</td><td><a href="../documentation/tutorials/first-auto-path/README.md">First Auto Path Tutorial</a></td><td><a href=".gitbook/assets/yapl-tratio-and-thetastar.png">yapl-tratio-and-thetastar.png</a></td></tr><tr><td><i class="fa-shield-halved">:shield-halved:</i></td><td><strong>How-To Guides</strong></td><td>Copy-pasteable recipes for loading JSON navgrids, adapting Choreo paths, enabling CBF opponent avoidance, and aiming while driving.</td><td><a href="../documentation/how-to/avoid-dynamic-obstacles-cbf.md">How-To Guides</a></td><td><a href=".gitbook/assets/yapl-cbf-obstacle-avoidance.png">yapl-cbf-obstacle-avoidance.png</a></td></tr><tr><td><i class="fa-compass">:compass:</i></td><td><strong>Understand How It Works</strong></td><td>Visual explanations of BitSet Theta* line-of-sight smoothing, t-ratio waypoint handoff, and alliance coordinate flipping.</td><td><a href="../documentation/understanding/pure-fsm-and-polyline-following.md">Understanding YAPL</a></td><td><a href=".gitbook/assets/yapl-alliance-flipping.png">yapl-alliance-flipping.png</a></td></tr><tr><td><i class="fa-code">:code:</i></td><td><strong>API &amp; Vendordep Reference</strong></td><td>Split vendordep artifacts (<code>yapl-core</code>, <code>yapl-commands2</code>, <code>yapl-commands3</code>), telemetry keys, and tuning defaults.</td><td><a href="../api-reference/README.md">API Reference</a></td><td><a href=".gitbook/assets/yapl-architecture.png">yapl-architecture.png</a></td></tr></tbody></table>
