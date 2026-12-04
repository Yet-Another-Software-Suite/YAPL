# DisabledRobotObstaclePromoter

**Package:** `yapl.core.nav`\
**Javadoc:** [`DisabledRobotObstaclePromoter`](https://javadocs.yassrobotics.com/yapl/yapl/core/nav/DisabledRobotObstaclePromoter.html)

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

| Method | Returns | Description |
| --- | --- | --- |
| `promote(String robotId, Translation2d position, double obstacleRadiusMeters)` | `PromotedObstacle` | Registers or updates a disabled robot obstacle |
| `demote(String robotId)` | `boolean` | Removes a robot once it resumes moving |
| `stampIntoNavGrid(NavGrid navGrid)` | `void` | Stamps all promoted obstacles into `navGrid`'s dynamic layer |
| `promotedObstacles()` | `Map<String, PromotedObstacle>` | Unmodifiable view of currently promoted obstacles |
| `clear()` | `void` | Clears all promoted obstacles |
