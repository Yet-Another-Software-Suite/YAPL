# RobotPhysicalSpec

**Package:** `yapl.core.config`\
**Javadoc:** [`RobotPhysicalSpec`](https://javadocs.yassrobotics.com/yapl/yapl/core/config/RobotPhysicalSpec.html)

Immutable 25-field `record` capturing robot mass, moment of inertia, wheel radius, drive gearing, motor model, current limit, four swerve module coordinates, and bumper dimensions.

```java
import yapl.core.config.RobotPhysicalSpec;
```

## Supported drive motors (`VALID_DRIVE_MOTORS`)

`krakenX60`, `krakenX60FOC`, `falcon500`, `falcon500FOC`, `vortex`, `NEO`, `CIM`, `miniCIM`.

## Helper methods

| Method | Returns | Description |
| --- | --- | --- |
| `isLeftRightSymmetric()` | `boolean` | `true` when FL/FR and BL/BR module coordinates are symmetric within `1e-6 m` |
| `externalBumperFrontMeters()` | `double` | Distance from robot center to front bumper edge |
| `externalBumperBackMeters()` | `double` | Distance from robot center to rear bumper edge |
| `externalBumperSideMeters()` | `double` | Distance from robot center to side bumper edge |
