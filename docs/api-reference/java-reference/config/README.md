# Configuration

Unified robot configuration, physical specs, motion profiles, PID gains, and ecosystem importers in `yapl.core.config`.

* [PathingConfig](pathing-config.md): validated master configuration builder with completeness reporting and JSON export.
* [RobotPhysicalSpec](robot-physical-spec.md): robot mass, inertia, gearing, wheel CoF, module coordinates, and bumper dimensions.
* [MotionProfile](motion-profile.md): default velocity, acceleration, voltage, tolerance, and handoff settings.
* [PidGains](pid-gains.md): validated `kP`, `kI`, `kD`, and `iZone` record.
* [Config Importers (YAGSL, YAMS, CTRE)](config-importers.md): automatic importers from YAGSL JSON, YAMS `SwerveDriveConfig`, and CTRE `TunerConstants`.
