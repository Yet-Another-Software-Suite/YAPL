# NavGridJsonLoader

**Package:** `yapl.core.nav`\
**Javadoc:** [`NavGridJsonLoader`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/nav/NavGridJsonLoader.html)

Loads `navgrid.json` files exported from YAPL Studio or custom field tools into a ready-to-use [NavGrid](nav-grid.md). Supports both `grid` bitmaps and `obstacles` rectangle lists.

```java
import yapl.core.nav.NavGridJsonLoader;
```

The grid you get is always `CENTER_RED`. A file can name its own coordinate system in a top-level `fieldCoordinateSystem` field. A file without it is read as `BLUE_WALL` and turned around, so every cell blocks the same part of the field.

 A file with no `grid` and no `obstacles` loads as an empty field, with no error.

## Factory methods

* **`fromPath(Path path)`** (`NavGrid`): Reads a `navgrid.json` file from disk (throws `IOException`).
* **`fromPath(Path path, FieldCoordinateSystem fileSystem)`** (`NavGrid`): Same, for a file written in `fileSystem`. Throws `IllegalArgumentException` if the file names a different one.
* **`fromString(String json)`** (`NavGrid`): Parses a `navgrid.json` string directly.
* **`fromString(String json, FieldCoordinateSystem fileSystem)`** (`NavGrid`): Same, for JSON written in `fileSystem`.

## Example

```java
Path gridFile = Filesystem.getDeployDirectory().toPath().resolve("yapl/navgrid.json");
NavGrid grid = NavGridJsonLoader.fromPath(gridFile);
```
