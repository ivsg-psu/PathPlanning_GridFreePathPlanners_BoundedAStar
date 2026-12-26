# Five functions that are in the PlannerTools library now

Several planners share them, so they got a repo of their own, [PlannerTools](https://github.com/ivsg-psu/PathPlanning_GridFreePathPlanners_PlannerTools) (Sean, 2026-12-25). These are BoundedAStar's last copies, with their tests, off MATLAB's path since 2026-12-26.

| Copy here | Use this instead | What the copy here still gets wrong |
|---|---|---|
| `fcn_BoundedAStar_checkReachability` | `fcn_PlannerTools_checkReachability` | the number of steps is always the number of points; in some large graphs, points that can be reached are given as not reachable |
| `fcn_BoundedAStar_calculatePointToLineDistSquared` | `fcn_PlannerTools_calculatePointToLineDistSquared` | |
| `fcn_BoundedAStar_polytopesNearLine` | `fcn_PlannerTools_polytopesNearLine` | |
| `fcn_BoundedAStar_countObstaclesInPath` | `fcn_PlannerTools_countObstaclesInPath` | |
| `fcn_Visibility_linePolytopeIntersections` | `fcn_PlannerTools_linePolytopeIntersections` | with several lines in one call, a line can get extra, wrong points |

The old names still work: short files in `Functions/DEPRECATED/` call the library.
