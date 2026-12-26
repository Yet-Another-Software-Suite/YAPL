# PidGains

**Package:** `yapl.core.config`\
**Javadoc:** [`PidGains`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/config/PidGains.html)

Immutable `record` holding non-negative finite `kP`, `kI`, `kD`, and `iZone` gains.

```java
import yapl.core.config.PidGains;
```

## Constructors and constants

```java
public record PidGains(double kP, double kI, double kD, double iZone)
public PidGains(double kP, double kI, double kD) // sets iZone = 0.0
public static final PidGains ZERO = new PidGains(0.0, 0.0, 0.0, 0.0);
```
