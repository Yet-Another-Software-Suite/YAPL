# NavGridJsonLoader

**Package:** `yapl.core.nav`\
**Javadoc:** [`NavGridJsonLoader`](https://javadocs.yassrobotics.com/yapl/yapl/core/nav/NavGridJsonLoader.html)

Loads `navgrid.json` files exported from YAPL Studio or custom field tools into a ready-to-use [NavGrid](nav-grid.md). Supports both `grid` bitmaps and `obstacles` rectangle lists.

```java
import yapl.core.nav.NavGridJsonLoader;
```

The grid is always `BLUE_WALL`. A file with no `grid` and no `obstacles` loads as an empty field, with no error.

## Factory methods

* **`fromPath(Path path)`** (`NavGrid`): Reads a `navgrid.json` file from disk (throws `IOException`).
* **`fromString(String json)`** (`NavGrid`): Parses a `navgrid.json` string directly.

## Example

```java
Path gridFile = Filesystem.getDeployDirectory().toPath().resolve("yapl/navgrid.json");
NavGrid grid = NavGridJsonLoader.fromPath(gridFile);
```
