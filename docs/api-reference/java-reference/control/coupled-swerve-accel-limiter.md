# CoupledSwerveAccelLimiter

**Package:** `yapl.core.control`\
**Javadoc:** [`CoupledSwerveAccelLimiter`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/control/CoupledSwerveAccelLimiter.html)

Physics-based swerve acceleration limiter that enforces three coupled envelopes every loop: tip-over (CG height vs wheelbase/trackwidth), carpet traction (`mu * g`), and speed-dependent motor back-EMF torque.

```java
import yapl.core.control.CoupledSwerveAccelLimiter;
import yapl.core.control.CoupledSwerveAccelLimiter.Config;
```

## Constructors

```java
public CoupledSwerveAccelLimiter(Config config)
public CoupledSwerveAccelLimiter(Config config, double maxAngularAccelRadPerSec2)
```

`Config` fields (with `Config.defaultSwerve()` values):
* **`maxSpeedMps`** (`4.8 m/s`), **`maxMotorAccelMps2`** (`12.0 m/s^2`), **`maxBrakeDecelMps2`** (`14.0 m/s^2`)
* **`wheelbaseMeters`** (`0.62 m`), **`trackwidthMeters`** (`0.62 m`), **`cgHeightMeters`** (`0.35 m`)
* **`tiltSafetyFactor`** (`0.85`, in `(0, 1]`), **`carpetFrictionMu`** (`1.15`)

## Methods

* **`limit(ChassisVelocities desired, double dtSeconds)`** (`ChassisVelocities`): Clamps acceleration of `desired` over `dtSeconds`.
* **`reset(double vxMps, double vyMps)`** (`void`): Resets tracked linear velocity.
* **`reset(double vxMps, double vyMps, double omegaRadPerSec)`** (`void`): Resets tracked linear and angular velocity.
* **`setXLockDefenseActive(boolean active)` / `isXLockDefenseActive()`** (`void` / `boolean`): While active, `limit(...)` returns zero right away. It does not turn the wheels into an X.
* **`maxTiltAccelMps2()`** (`double`): Computed tip-over acceleration ceiling.
* **`maxSkidAccelMps2()`** (`double`): Computed carpet-friction acceleration ceiling.
* **`maxMotorForwardAccelMps2(double currentSpeedMps)`** (`double`): Remaining motor acceleration at `currentSpeedMps`.
