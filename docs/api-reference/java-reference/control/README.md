# Control

Closed-loop path following, terminal alignment, acceleration limiting, and handoff generation in `yapl.core.control`.

* [PolylineFollower](polyline-follower.md): geometric polyline tracker with cross-track correction and projection handoff.
* [PolarDriveToPose](polar-drive-to-pose.md): smooth polar close-in pose aligner with convergence hold timer.
* [CoupledSwerveAccelLimiter](coupled-swerve-accel-limiter.md): physics-based tilt, skid, and motor-torque acceleration limiter.
* [AutoHandoffGenerator](auto-handoff-generator.md): computes geometry-derived handoff radii and corner speeds for waypoint chains.
* [PathSpeedLimits](path-speed-limits.md): speed limits for braking in time for corners and for the end of a route.
