# Config Importers (YAGSL, YAMS, CTRE)

**Package:** `yapl.core.config`\
**Javadoc:** [`YagslConfigImporter`](https://javadocs.yassrobotics.com/yapl/yapl/core/config/YagslConfigImporter.html), [`YamsSwerveConfigImporter`](https://javadocs.yassrobotics.com/yapl/yapl/core/config/YamsSwerveConfigImporter.html), [`CtreSwerveConfigImporter`](https://javadocs.yassrobotics.com/yapl/yapl/core/config/CtreSwerveConfigImporter.html)

Three zero-dependency importers that populate a [PathingConfig.Builder](pathing-config.md) from your existing drivetrain configuration. You can also call the shorthand `PathingConfig.builderFromYagsl(...)`, `builderFromYams(...)`, and `builderFromCtre(...)` methods.

```java
import yapl.core.config.CtreSwerveConfigImporter;
import yapl.core.config.YagslConfigImporter;
import yapl.core.config.YamsSwerveConfigImporter;
```

## Entry points

| Importer | Method | Source |
| --- | --- | --- |
| `YagslConfigImporter` | `importInto(Path swerveDir, PathingConfig.Builder builder)` | YAGSL `deploy/swerve/` JSON directory |
| `YamsSwerveConfigImporter` | `importInto(Object yamsSwerveDriveConfig, PathingConfig.Builder builder)` | YAMS `SwerveDriveConfig` instance (via reflection) |
| `CtreSwerveConfigImporter` | `importInto(Class<?> tunerConstantsClass, PathingConfig.Builder builder)` | CTRE Phoenix 6 `TunerConstants` class (via reflection) |

Fields not present in the source (such as robot MOI or bumper offset) are flagged by `builder.inspectCompleteness()` so you can fill them in before calling `build()`.
