# YAPL Studio

YAPL Studio is a path editor for YAPL. It is one HTML file with nothing to install: open `studio/index.html` in Chrome or Edge.

**Start here:** [How do I use YAPL Studio?](../docs/documentation/how-to/use-yapl-studio.md)

## What it does

* Shows the 2026 REBUILT field with its walls, and warns you when the robot would hit one.
* Draws a route around walls and opponents while you drag them.
* Places events along the path by progress, distance left, time or position.
* **Auto-Optimize** smooths the path and turns the robot to face the way it travels. **Undo** puts it back.
* Reads your robot's size from your project's `src/main/deploy/` folder, in Chrome and Edge.
* **Tap-to-Go (DS) mode:** switches the field canvas into a touch-friendly Driver Station controller over NT4 WebSockets (`ws://<robot>:5810/nt/yapl-touch`) with tap-to-set pose, drag-for-heading, live robot pose/route preview, and explicit **Send Goal** / **Cancel / Stop** controls publishing `/YAPL/TouchGoal/*`. Open `studio/index.html?mode=touch&robot=10.TE.AM.2` to launch directly in Tap-to-Go mode.

## What you can export

* **`navgrid.json`:** the field map. YAPL loads it as it is.
* **Commands v3 Java:** use the `WAYPOINTS` list. Leave out `registerEvents`, which does not compile yet.
* **YAPL Path JSON:** can be opened in Studio again, and YAPL's `PathImporter` loads it.

Studio measures from the center of a 16.541 m by 8.069 m field, with `+X` toward the Blue wall. The files it exports say so in `fieldCoordinateSystem`. When you open a path file without that field, Studio reads it as measured from the Blue corner and converts it.
