# The straight planner is in the PlannerTools library now

`fcn_BoundedAStar_straightPlanner` is `fcn_PlannerTools_planStraightPath` since the release PlannerTools_2026_12_27 of [PlannerTools](https://github.com/ivsg-psu/PathPlanning_GridFreePathPlanners_PlannerTools) (Sean, Q051; W032). This is BoundedAStar's last copy, with its test, off MATLAB's path since 2026-12-27. The inputs and their order are the same.

What the copy here still gets wrong, as PlannerTools reports it: where obstacles overlap, the shared part counts once for each of them in the distances; the cost is NaN when the path passes near an obstacle whose cost is Inf; obstacles about 1e-9 units across are missed. The library stops with an error when an obstacle has no valid cost.

The old name still works: a short file in `Functions/DEPRECATED/` calls the library.
