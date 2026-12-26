# MotionProfile

**Package:** `yapl.core.config`\
**Javadoc:** [`MotionProfile`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/config/MotionProfile.html)

Immutable `record` storing default velocity, acceleration, battery voltage, end tolerances, and intermediate handoff radius inside [PathingConfig](pathing-config.md).

```java
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.DegreesPerSecondPerSecond;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;

import yapl.core.config.MotionProfile;
```

## Factory methods (`Measure` overloads)

* **`of(LinearVelocity maxLinearVelocity, LinearAcceleration maxLinearAcceleration, AngularVelocity maxAngularVelocity, AngularAcceleration maxAngularAcceleration)`** (`MotionProfile`): Creates a profile from WPILib measures using default `12.0 V` nominal voltage and default tolerances.
* **`of(LinearVelocity maxLinearVelocity, LinearAcceleration maxLinearAcceleration, AngularVelocity maxAngularVelocity, AngularAcceleration maxAngularAcceleration, Voltage nominalVoltage, Distance endTranslationTolerance, Angle endRotationTolerance, Distance intermediateHandoffRadius)`** (`MotionProfile`): Creates a profile from WPILib measures for every physical quantity.

## Constants and degree helpers

* **`DEFAULT_NOMINAL_VOLTAGE`** (`12.0`): Nominal FRC battery voltage in volts.
* **`DEFAULT_END_TRANSLATION_TOLERANCE_METERS`** (`0.03`): Default final translation tolerance in meters.
* **`DEFAULT_END_ROTATION_TOLERANCE_RAD`** (`Math.toRadians(2.0)`): Default final heading tolerance in radians.
* **`DEFAULT_INTERMEDIATE_HANDOFF_RADIUS_METERS`** (`0.45`): Default intermediate waypoint handoff radius in meters.
* **`maxAngularVelocityDegPerSec()`** (`double`): Returns maximum angular speed in degrees per second.
* **`maxAngularAccelerationDegPerSec2()`** (`double`): Returns maximum angular acceleration in degrees per second squared.
* **`endRotationToleranceDeg()`** (`double`): Returns final heading tolerance in degrees.

## Example

```java
MotionProfile profile =
    MotionProfile.of(
        MetersPerSecond.of(4.5),
        MetersPerSecondPerSecond.of(6.5),
        DegreesPerSecond.of(360.0),
        DegreesPerSecondPerSecond.of(720.0));
```
