# MotionProfile

**Package:** `yapl.core.config`\
**Javadoc:** [`MotionProfile`](https://javadocs.yassrobotics.com/yapl/yapl/core/config/MotionProfile.html)

Immutable `record` storing default velocity, acceleration, battery voltage, end tolerances, and intermediate handoff radius inside [PathingConfig](pathing-config.md).

```java
import yapl.core.config.MotionProfile;
```

## Defaults and degree helpers

| Constant / Method | Value / Returns | Description |
| --- | --- | --- |
| `DEFAULT_NOMINAL_VOLTAGE` | `12.0` | Nominal FRC battery voltage (V) |
| `DEFAULT_END_TRANSLATION_TOLERANCE_METERS` | `0.03` | Default final translation tolerance (m) |
| `DEFAULT_END_ROTATION_TOLERANCE_RAD` | `Math.toRadians(2.0)` | Default final heading tolerance (rad) |
| `DEFAULT_INTERMEDIATE_HANDOFF_RADIUS_METERS` | `0.45` | Default intermediate waypoint handoff radius (m) |
| `maxAngularVelocityDegPerSec()` | `double` | Max angular velocity in degrees per second |
| `maxAngularAccelerationDegPerSec2()` | `double` | Max angular acceleration in degrees per second squared |
| `endRotationToleranceDeg()` | `double` | Final heading tolerance in degrees |
