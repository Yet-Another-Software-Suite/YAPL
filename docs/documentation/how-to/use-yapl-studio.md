---
icon: pen-ruler
description: Draw a path in your browser, then use it in your robot code.
---

# How do I use YAPL Studio?

**YAPL Studio** is a path editor that runs in your browser. You place waypoints on the field, see the route around obstacles, and copy the result into your robot code.

It is one file in the YAPL download: `studio/index.html`. Nothing to install. If you don't have it yet, download YAPL as shown in [Install YAPL](../tutorials/install-yapl.md).

{% stepper %}
{% step %}
### Open it and set your robot's size

1. Open `studio/index.html` in Chrome or Edge.
2. Open the **Robot & Grid** tab and type your bumper length, bumper width and top speed.
3. Set **Inflation (m)** to half your robot's diagonal, plus 0.05 m. The starting value of 0.36 m is too small for most robots.

<figure><img src="../.gitbook/assets/yapl-studio-workspace.png" alt="YAPL Studio with the Robot and Grid tab open. The field shows blocked cells around the walls, the robot's outline and a cyan route."><figcaption><p>The Robot & Grid tab, with blocked cells shown on the field.</p></figcaption></figure>

**Check it:** the robot drawn on the field has the shape of your bumpers. Tick **Show NavGrid Blocked Cells** to see the inflated walls.
{% endstep %}

{% step %}
### Place your waypoints

Choose **+ Waypoint** and click the field. Drag a point to move it, and set its heading in the sidebar. To see how the route reacts to another robot, choose **+ Opponent** and drag the red circle.

<figure><img src="../.gitbook/assets/yapl-studio-live-routing.gif" alt="A cyan route bending around a red opponent circle as the circle moves across the field"><figcaption><p>The cyan route changes as the opponent moves.</p></figcaption></figure>

**Check it:** the top bar shows no collision warning.
{% endstep %}

{% step %}
### Add events

An event runs a robot action partway along the path, such as lowering an intake. Open **Events & Obs**, press **+ Add**, and choose when it runs.

<figure><img src="../.gitbook/assets/yapl-studio-events.png" alt="The Events and Obs tab, with a list of events in the order they run and a circle on the field for a position trigger"><figcaption><p>Events are listed in the order they run.</p></figcaption></figure>

**Check it:** the event appears in the list. Write down its name and number, because you will type them into your code.
{% endstep %}

{% step %}
### Copy the waypoints into your code

Press **Export / Import**, open the **Commands v3 Java** tab, and copy the `WAYPOINTS` list. Put it in a class like this one, and add your events by hand:

```java
package first.robot;

import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yapl.core.AllianceFlipper;
import yapl.core.events.PathEvent;
import yapl.core.trajectory.AutoPath;
import yapl.core.trajectory.PathImporter;

public final class StudioRoute {
  // Paste the waypoints from YAPL Studio here.
  private static final List<Pose2d> WAYPOINTS =
      List.of(
          new Pose2d(6.3, 0.0, Rotation2d.fromDegrees(180.0)),
          new Pose2d(1.8, 0.0, Rotation2d.fromDegrees(-90.0)));

  // Type your events by hand.
  private static final List<PathEvent> EVENTS =
      List.of(PathEvent.atProgress(0.5, "deployIntake"));

  private StudioRoute() {}

  public static AutoPath create() {
    return PathImporter.fromWaypoints("StudioRoute", WAYPOINTS, 2.0, EVENTS)
        .withAllianceFlipper(
            new AllianceFlipper(16.541, 8.069, AllianceFlipper.FlipMode.ROTATIONAL_180));
  }
}
```

Follow it with [`PathingCommands.followAutoPath(...)`](import-external-paths.md#follow-the-path).

<figure><img src="../.gitbook/assets/yapl-studio-export.png" alt="The Export and Import window, with tabs for path JSON, navgrid.json and Commands v3 Java"><figcaption><p>Each tab is a different thing you can export.</p></figcaption></figure>

{% hint style="warning" %}
**Leave out the exported `registerEvents` method.** It does not compile. To load the events and the speed of each waypoint without typing them, download the **YAPL Path JSON** file and [import it](import-external-paths.md) instead.
{% endhint %}

**Check it:** `./gradlew build` says `BUILD SUCCESSFUL`.
{% endstep %}

{% step %}
### Export the field map

In the same window, open the **navgrid.json** tab and press **Download File**. Save it as `src/main/deploy/yapl/navgrid.json`, then [load it](load-navgrid-json.md).

**Check it:** your robot code starts without a file error.
{% endstep %}
{% endstepper %}

## If it does not work

* **The robot drives through a wall that the cyan route avoids:** `followAutoPath` drives straight from one waypoint to the next. Add waypoints until the straight lines are clear, or use [`pathfindToPose`](../../api-reference/java-reference/commands/pathing-commands.md), which plans around walls.
* **An old path file looks right but its numbers changed:** Studio converts files that have no `fieldCoordinateSystem` field from the Blue corner origin. The route on the field is the same.
* **Open deploy/ does nothing:** your browser can't open folders. Use Chrome or Edge.
* **An event runs too early or too late:** a time trigger does not wait for a slow robot. Use distance or position instead.

{% hint style="info" %}
Studio measures from the center of a 16.541 m by 8.069 m field, with `+X` toward the Blue wall on the left. The pictures on this page show an older version, which measured from the Blue corner. That is WPILib's size for the 2026 welded field, and `AutoPath` uses the same one by default.
{% endhint %}
