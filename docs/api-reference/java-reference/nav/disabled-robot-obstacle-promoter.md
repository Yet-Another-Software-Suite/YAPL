# DisabledRobotObstaclePromoter

**Package:** `yapl.core.nav`\
**Javadoc:** [`DisabledRobotObstaclePromoter`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/nav/DisabledRobotObstaclePromoter.html)

Tracks stationary disabled robots on the field and stamps them into a [NavGrid](nav-grid.md) with combined self-radius and safety-margin inflation.

```java
import yapl.core.nav.DisabledRobotObstaclePromoter;
import yapl.core.nav.DisabledRobotObstaclePromoter.PromotedObstacle;
```

## Constructor

```java
public DisabledRobotObstaclePromoter(double selfRadiusMeters, double safetyMarginMeters)
```

## Methods

* **`promote(String robotId, Translation2d position, double obstacleRadiusMeters)`** (`PromotedObstacle`): Registers or updates a disabled robot obstacle.
* **`demote(String robotId)`** (`boolean`): Removes a robot once it resumes moving.
* **`stampIntoNavGrid(NavGrid navGrid)`** (`void`): Adds the promoted robots to the dynamic layer. It does not clear old ones, so call `navGrid.clearDynamicObstacles()` first.
* **`promotedObstacles()`** (`Map<String, PromotedObstacle>`): Unmodifiable view of currently promoted obstacles.
* **`clear()`** (`void`): Clears all promoted obstacles.
