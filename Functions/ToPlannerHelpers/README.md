# Helper functions that several planners share

Kept together here while Sean decides whether they get a repo of their own (Q019, 2026-12-23: "For now, please keep them in a folder while we make this decision").

| Function | Used by |
|---|---|
| `fcn_BoundedAStar_checkReachability` | medial axis, A\* scripts, timespace scripts |
| `fcn_BoundedAStar_polytopesNearLine` | bounded A\*, straight planner |
| `fcn_BoundedAStar_calculatePointToLineDistSquared` | `polytopesNearLine` |
| `fcn_BoundedAStar_countObstaclesInPath` | straight-planner scripts |
| `fcn_Visibility_linePolytopeIntersections` | bounded A\* |

Each has its test beside it. The full map of callers is in `Documents/Documentation_BoundedAStar_functionMoves_map.md`.
