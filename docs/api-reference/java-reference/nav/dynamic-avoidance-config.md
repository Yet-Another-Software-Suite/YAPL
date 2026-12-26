# DynamicAvoidanceConfig

**Package:** `yapl.core.nav`\
**Javadoc:** [`DynamicAvoidanceConfig`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/nav/DynamicAvoidanceConfig.html)

Immutable tuning record controlling detour caps, obstacle inflation, replan throttling, and stuck-escape recovery for [DynamicPathFollower](dynamic-path-follower.md).

```java
import yapl.core.nav.DynamicAvoidanceConfig;
```

## Fields and defaults

* **`maxDetourOverheadMeters`** (2.8 m): Max extra distance allowed for a dynamic detour.
* **`avoidAllies`** (true): not used by YAPL yet. Leave your partners out of the list you pass to `computeVelocity(...)` if you don't want to avoid them.
* **`robotInflationMeters`** (0.58 m): Dynamic circle radius stamped around other robots.
* **`replanCooldownSec`** (0.25 s): Minimum time between consecutive replans.
* **`stuckWindowSec`** (0.90 s): Window used to detect stalled progress.
* **`minProgressMeters`** (0.35 m): Minimum progress required per `stuckWindowSec`.
* **`escapeDurationSec`** (0.75 s): Duration of lateral escape maneuver when stuck.

## Factory methods

* `defaults()`: returns field-tested defaults.
* `builder()` / `toBuilder()`: fluent builder with matching setter names.
