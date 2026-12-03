# Use YAPL Studio

**YAPL Studio** (`studio/index.html`) is a standalone browser path editor for YAPL. You can draw waypoints, preview live any-angle Theta* obstacle routing (smooth line-of-sight paths around field walls), place mechanism triggers, and export JSON or Commands v3 Java without installing desktop software.

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL supports legacy `BLUE_WALL` (2026 REBUILT testing) alongside WPILib 2027 SystemCore `CENTER_RED` via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (`NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## Before you start

* Open `studio/index.html` in Chrome or Edge (needed if you want to load your `src/main/deploy/` folder directly).
* Have your robot's bumper length, bumper width, and max speed handy (or export `deploy/yapl/yapl_config.json` from [`YaplUniversalConfig`](../../api-reference/packages/yapl-core-config.md)).

{% stepper %}
{% step %}
### Load your robot specs

Click **Open deploy/** and select your robot project's `src/main/deploy/` folder, or enter bumper size and speed limits manually in the **Robot & Grid** tab. Toggle **Show NavGrid Blocked Cells** to inspect the inflated obstacle cells around field structures.

<figure><img src="../.gitbook/assets/yapl-studio-workspace.png" alt="YAPL Studio workspace showing the Robot and Grid tab, inflated NavGrid blocked cells, robot footprint, and cyan Theta* route"><figcaption><p>YAPL Studio with robot bumper specs, speed limits, and inflated NavGrid cells displayed on the field.</p></figcaption></figure>

**Check it:** The robot footprint on the field matches your bumper dimensions and your max velocity updates in the sidebar.
{% endstep %}

{% step %}
### Place waypoints and check live routing

Click on the field to add waypoints, drag handles to adjust positions, and set headings for each point. YAPL Studio runs any-angle Theta* live around static obstacles and draggable red opponent circles.

<figure><img src="../.gitbook/assets/yapl-studio-live-routing.gif" alt="Animated preview of YAPL Studio dynamically rerouting a cyan Theta* path around a moving red opponent circle while playing back the robot along the timeline"><figcaption><p>Live any-angle Theta* rerouting around a moving opponent circle with real-time timeline playback.</p></figcaption></figure>

**Check it:** The cyan route clears all walls, hubs, pillars, and opponent circles with zero collision warnings in the top bar.
{% endstep %}

{% step %}
### Add mechanism event triggers

Open the **Events & Obs** tab and add triggers using any of YAPL's four [`YaplPathEvent.TriggerType`](../../api-reference/packages/yapl-core-events.md) modes: `PROGRESS_RATIO`, `REMAINING_DISTANCE_METERS`, `ELAPSED_TIME`, or draggable `POSE_RADIUS` zones.

<figure><img src="../.gitbook/assets/yapl-studio-events.png" alt="YAPL Studio Events and Obstacles tab showing chronologically sorted mechanism triggers and POSE_RADIUS zones on the field"><figcaption><p>Mechanism event triggers sorted chronologically in the sidebar and highlighted on the field.</p></figcaption></figure>

**Check it:** Your events sort automatically in chronological execution order and highlight along the preview timeline.
{% endstep %}

{% step %}
### Optimize and export

Click **Auto-Optimize** to smooth drive time and align travel headings (click **Undo** if you want your manual headings back). Then click **Export / Import** to save **YAPL Path JSON** to `src/main/deploy/yapl/`, export `navgrid.json`, or copy the generated Commands v3 Java snippet.

<figure><img src="../.gitbook/assets/yapl-studio-export.png" alt="YAPL Studio Export and Import dialog showing generated YAPL Path JSON and Commands v3 export options after Auto-Optimize"><figcaption><p>Exporting an optimized path to YAPL JSON, navgrid.json, or Commands v3 Java directly from the browser.</p></figcaption></figure>

**Check it:** Your exported `.json` file loads cleanly with [`YaplPathImporter.importPath(...)`](../../api-reference/packages/yapl-core-trajectory.md) in Java.
{% endstep %}
{% endstepper %}

## Troubleshooting

* **Open deploy/ button is disabled:** Your browser doesn't support the File System Access API. Use Chrome or Edge, or paste/download JSON files manually.
* **Route shows a collision warning:** Drag the waypoint away from the inflated obstacle boundary, or check that your intake extension length in the **Robot & Grid** tab matches your physical robot.
* **Event fires too early or late:** Switch from `ELAPSED_TIME` to `REMAINING_DISTANCE_METERS` or `POSE_RADIUS` so the trigger stays accurate even when dynamic obstacle avoidance slows the robot down.