# AttcCbfSafetyFilter

**Package:** `yapl.core.safety`\
**Javadoc:** [`AttcCbfSafetyFilter`](https://javadocs.yassrobotics.com/yapl/yapl/core/safety/AttcCbfSafetyFilter.html)

Adversarial Time-to-Collision Control Barrier Function (aTTC-CBF) filter for moving opponent robots. Inflates each obstacle tube using its velocity, worst-case adversarial acceleration over `horizonSec`, and sensor uncertainty, with optional soft-yield tangential sliding.

```java
import yapl.core.safety.AttcCbfSafetyFilter;
import yapl.core.safety.AttcCbfSafetyFilter.AdversarialObstacle;
```

## Constructor and factory

```java
public AttcCbfSafetyFilter(double alphaGain, double horizonSec, double maxSpeedMps)
public static AttcCbfSafetyFilter softYieldDefaults(double maxSpeedMps)
```

`softYieldDefaults` sets `alphaGain = 1.10`, `horizonSec = 0.20 s`, `pushThroughSlackMps = 0.65 m/s`, and `tangentialSlideWeight = 0.45`.

## Methods

| Method | Returns | Description |
| --- | --- | --- |
| `withSoftYield(double pushThroughSlackMps, double tangentialSlideWeight)` | `AttcCbfSafetyFilter` | Returns a configured copy with soft-yield slide parameters |
| `effectiveTubeRadiusMeters(AdversarialObstacle obs)` | `double` | Computes inflated safety tube radius for `obs` |
| `filter(Translation2d egoPos, ChassisVelocities desired, List<AdversarialObstacle> obstacles)` | `ChassisVelocities` | Projects `desired` onto the safe velocity set |
| `getPushThroughSlackMps()` / `getTangentialSlideWeight()` | `double` | Configured soft-yield parameters |
