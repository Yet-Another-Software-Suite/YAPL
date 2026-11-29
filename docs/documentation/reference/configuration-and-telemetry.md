---
icon: table
---

# Configuration, Telemetry & Troubleshooting

## `MotionConstraints` defaults

| Field | `defaultSwerve()` | What it controls |
| --- | --- | --- |
| `maxLinearMps` | `4.5 m/s` | Peak cruise speed along the polyline |
| `maxLinearAccelMps2` | `4.5 m/s²` | Acceleration cap (lower this when elevator is raised!) |
| `maxAngularRadPerSec` | `2π rad/s` | Peak chassis turn rate |
| `positionToleranceMeters` | `0.05 m` | Final X/Y arrival tolerance |
| `headingToleranceRad` | `3.0°` | Final heading arrival tolerance |
| `terminalHandoffRadiusMeters` | `0.80 m` | Distance where `PolylineFollower` hands off to `PolarDriveToPose` |
| `stallTimeoutSeconds` | `5.0 s` | Safety cutoff if pinned by defense |

## `YaplTelemetry` DataLog topics

| Topic | Type | Description |
| --- | --- | --- |
| `YAPL/State` | `String` | Current `MotionState` (`IDLE`, `PATHFINDING`, `FOLLOWING`, `APPROACHING`, `ARRIVED`, `STALLED`) |
| `YAPL/GoalPose` | `Pose2d` struct | Active alliance-flipped goal pose |
| `YAPL/DistanceToGoalMeters` | `double` | Straight-line remaining distance |
| `YAPL/CrossTrackErrorMeters` | `double` | Lateral distance from the active polyline segment |

## Common troubleshooting

* **First path in auto takes 15-30 ms?** Call `controller.warmup()` once in `robotInit()`.
* **Pathfinder returns empty path?** Check whether your start or goal pose sits *inside* an inflated static obstacle rectangle.
* **Robot keeps moving after button release in Commands v3?** Always use `YaplCommands3.pathfindToPose(...)` so `.whenCanceled(...)` calls `drive.stop()`.
