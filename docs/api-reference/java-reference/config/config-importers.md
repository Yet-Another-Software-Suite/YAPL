# Config Importers (YAGSL, YAMS, CTRE)

**Package:** `yapl.core.config`\
**Javadoc:** [`YagslConfigImporter`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/config/YagslConfigImporter.html), [`YamsSwerveConfigImporter`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/config/YamsSwerveConfigImporter.html), [`CtreSwerveConfigImporter`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/config/CtreSwerveConfigImporter.html)

Three importers that populate a [PathingConfig.Builder](pathing-config.md) from your existing drivetrain configuration. You can also call the shorthand `PathingConfig.builderFromYagsl(...)`, `builderFromYams(...)`, and `builderFromCtre(...)` methods.

```java
import yapl.core.config.CtreSwerveConfigImporter;
import yapl.core.config.YagslConfigImporter;
import yapl.core.config.YamsSwerveConfigImporter;
```

## Entry points

* **YagslConfigImporter**: `importInto(Path swerveDir, PathingConfig.Builder builder)` reads the YAGSL `deploy/swerve/` folder.
* **YamsSwerveConfigImporter**: `importInto(Object yamsSwerveDriveConfig, PathingConfig.Builder builder)` reads a YAMS `SwerveDriveConfig`, by reflection.
* **CtreSwerveConfigImporter**: `importInto(Object frontLeft, Object frontRight, Object backLeft, Object backRight, PathingConfig.Builder builder)` reads the four `SwerveModuleConstants` objects in CTRE's `TunerConstants`, by reflection.

Fields not present in the source (such as robot MOI or bumper offset) are flagged by `builder.inspectCompleteness()` so you can fill them in before calling `build()`.
