# DynamicPathFollowerConfig

**Package:** `yapl.core.nav`\
**Javadoc:** [`DynamicPathFollowerConfig`](https://javadocs.yassrobotics.com/yapl/yapl/core/nav/DynamicPathFollowerConfig.html)

Immutable configuration record for [DynamicPathFollower](dynamic-path-follower.md). Build with `DynamicPathFollowerConfig.defaults()` or `DynamicPathFollowerConfig.builder()`.

```java
import yapl.core.nav.DynamicPathFollowerConfig;
```

## Key fields and defaults

| Field | Default | Units | Purpose |
| --- | --- | --- | --- |
| `maxLinearSpeedMps` | `4.6` | `m/s` | Maximum cruise velocity |
| `minCruiseSpeedMps` | `1.8` | `m/s` | Minimum cruise floor between waypoints |
| `cruiseSpeedGain` | `3.8` | `1/s` | Proportional speed ramp gain |
| `waypointHandoffRadiusMeters` | `0.75` | `m` | Distance to advance to next waypoint |
| `goalDriftReplanMeters` | `0.85` | `m` | Goal shift that triggers a replan |
| `blockingCorridorRadiusMeters` | `0.95` | `m` | Corridor check radius for moving robots |
| `finalSlowdownRadiusMeters` | `0.65` | `m` | Distance to begin final deceleration |
| `goalToleranceMeters` | `0.16` | `m` | Arrival threshold when `holdAtGoal` is `true` |
| `finalRampGain` | `2.8` | `1/s` | Final approach proportional gain |
| `bypassCommitSec` | `1.6` | `s` | Lock duration for chosen bypass side |
| `cbfObstacleRadiusMeters` | `0.42` | `m` | CBF obstacle clearance radius |
| `cbfMaxClosingSpeedMps` | `1.4` | `m/s` | Max closing speed allowed by soft CBF |
| `cbfSlackMeters` | `0.04` | `m` | Small CBF slack to prevent chattering |
| `enableCbfFilter` | `true` | `boolean` | Enables or disables the internal CBF filter |

## Factory methods

* `defaults()`: returns a record with all defaults above.
* `builder()`: returns a mutable `Builder` initialized to defaults.
* `toBuilder()`: copies this record into a new `Builder` for targeted overrides.
