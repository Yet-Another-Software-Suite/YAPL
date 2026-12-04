# Navigation

Occupancy grids, any-angle pathfinding, dynamic replanning, path caching, and disabled-robot promotion in `yapl.core.nav`.

* [NavGrid](nav-grid.md): 2D static and dynamic occupancy grid with narrow-gap sealing and walkable-cell snapping.
* [NavGridJsonLoader](nav-grid-json-loader.md): loads `navgrid.json` files exported by YAPL Studio or custom tools.
* [Pathfinder](pathfinder.md): minimal interface implemented by grid and graph pathfinders.
* [BitSetThetaStarPathfinder](bitset-theta-star-pathfinder.md): zero-GC BitSet-backed Theta* any-angle pathfinder with static fallback.
* [DynamicPathFollower](dynamic-path-follower.md): live replanning follower for moving goals and active traffic.
* [DynamicPathFollowerConfig](dynamic-path-follower-config.md): speed, handoff, replan, and CBF tuning for `DynamicPathFollower`.
* [DynamicAvoidanceConfig](dynamic-avoidance-config.md): detour cap, inflation, cooldown, and stuck-escape settings.
* [BoundedPathCache](bounded-path-cache.md): epoch-aware LRU cache for repeated path queries.
* [DisabledRobotObstaclePromoter](disabled-robot-obstacle-promoter.md): promotes stationary disabled robots into inflated `NavGrid` obstacles.
