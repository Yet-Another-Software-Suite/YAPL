# YAPL Studio

YAPL Studio is a path editor for YAPL. It is one HTML file with nothing to install: open `studio/index.html` in Chrome or Edge.

**Start here:** [How do I use YAPL Studio?](../docs/documentation/how-to/use-yapl-studio.md)

## What it does

* Shows the 2026 REBUILT field with its walls, and warns you when the robot would hit one.
* Draws a route around walls and opponents while you drag them.
* Places events along the path by progress, distance left, time or position.
* **Auto-Optimize** smooths the path and turns the robot to face the way it travels. **Undo** puts it back.
* Reads your robot's size from your project's `src/main/deploy/` folder, in Chrome and Edge.

## What you can export

* **`navgrid.json`:** the field map. YAPL loads it as it is.
* **Commands v3 Java:** use the `WAYPOINTS` list. Leave out `registerEvents`, which does not compile yet.
* **YAPL Path JSON:** can be opened in Studio again. YAPL's `PathImporter` can't read it yet.

Studio measures from the center of a 16.541 m by 8.069 m field, with `+X` toward the Blue wall. The files it exports say so in `fieldCoordinateSystem`. When you open a path file without that field, Studio reads it as measured from the Blue corner and converts it.
