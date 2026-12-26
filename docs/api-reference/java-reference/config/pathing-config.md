# PathingConfig

**Package:** `yapl.core.config`\
**Javadoc:** [`PathingConfig`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/config/PathingConfig.html)

Master configuration object holding a robot's [RobotPhysicalSpec](robot-physical-spec.md), [MotionProfile](motion-profile.md), and translation, rotation, and cross-track [PidGains](pid-gains.md). Tracks every imported and overridden field and refuses to build until all required fields are present.

```java
import yapl.core.config.PathingConfig;
```

{% hint style="info" %}
The limits and gains here describe your robot. They are not sent to the controllers. Set those with [MotionConstraints](../core/motion-constraints.md) and the controllers' constructors.
{% endhint %}

## Builder entry points

* **`builder()`** (`PathingConfig.Builder`): Starts an empty builder.
* **`builderFromYagsl(Path swerveDir)`** (`PathingConfig.Builder`): Pre-populates from YAGSL `deploy/swerve/` JSON files.
* **`builderFromYams(Object yamsSwerveDriveConfig)`** (`PathingConfig.Builder`): Pre-populates from a YAMS `SwerveDriveConfig`.
* **`builderFromCtre(Object frontLeft, Object frontRight, Object backLeft, Object backRight)`** (`PathingConfig.Builder`): Pre-populates from the four CTRE Phoenix 6 `SwerveModuleConstants` objects in your `TunerConstants`.

## Inspection and export

* **`source()`** (`ImportSource`): Origin of the config (`HARDCODED`, `YAGSL`, `YAMS`, or `CTRE`).
* **`physicalSpec()` / `basePhysicalSpec()`** (`RobotPhysicalSpec`): Final (or pre-override base) physical spec.
* **`motionProfile()` / `baseMotionProfile()`** (`MotionProfile`): Final (or pre-override base) motion profile.
* **`translationPid()` / `rotationPid()` / `crossTrackPid()`** (`PidGains`): Final PID gains (matching `base*Pid()` accessors also exist).
* **`toYaplConfigJson()`** (`String`): Makes the JSON that YAPL Studio reads. It does not include the PID gains.
* **`writeYaplConfig(Path outputPath)`** (`void`): Writes YAPL Studio JSON to disk.

## Key `Builder` methods

* **Physical spec:** `fromPhysicalSpec(...)`, `holonomicMode(...)`, `robotMassKg(...)`, `robotMoiKgM2(...)`, `driveWheelRadiusMeters(...)`, `driveGearing(...)`, `maxDriveSpeedMps(...)`, `wheelCof(...)`, `driveMotorType(...)`, `driveCurrentLimitAmps(...)`, `motorMaxAngularVelocityRadPerSec(...)`, `motorMaxTorqueNm(...)`, `symmetricModuleLocations(halfX, halfY)`, `moduleLocations(...)`, `bumperSizeMeters(length, width)`, `bumperOffsetMeters(x, y)`.
* **Motion profile:** `maxLinearVelocityMps(...)`, `maxLinearAccelerationMps2(...)`, `maxAngularVelocityRadPerSec(...)` / `DegPerSec(...)`, `maxAngularAccelerationRadPerSec2(...)` / `DegPerSec2(...)`, `nominalVoltage(...)`, `endTranslationToleranceMeters(...)`, `endRotationToleranceRad(...)` / `Deg(...)`, `intermediateHandoffRadiusMeters(...)`.
* **PID gains:** `translationPid(kP, kI, kD)`, `rotationPid(kP, kI, kD)`, `crossTrackPid(kP, kI, kD)` (each also accepts a [PidGains](pid-gains.md) record).
* **Validation:** `inspectCompleteness()` returns a `ConfigCompletenessReport` (`isComplete()`, `formatSummary()`) before calling `build()`.
