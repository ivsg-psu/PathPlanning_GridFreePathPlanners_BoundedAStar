# Old functions that the tuning app still needs

Don't use these in new code. Only the app `Studies/app_gui_cost_function_tuning_front_end.mlapp` calls them, and an app can be changed only in MATLAB's App Designer. They stay on MATLAB's path so that the app can find them.

| Function | Use this instead |
|---|---|
| `fcn_algorithm_Astar` | `fcn_BoundedAStar_planPathOnGraph` |
| `fcn_algorithm_generate_cost_graph` | `fcn_BoundedAStar_generateCostGraph` |
| `fcn_algorithm_generate_dilation_robustness_matrix` | `fcn_VGraph_generateDilationRobustnessMatrix` |
| `fcn_check_reachability` | `fcn_PlannerTools_checkReachability` (PlannerTools library) |
| `fcn_visibility_clear_and_blocked_points_global` | `fcn_VGraph_clearAndBlockedPointsGlobal` |
| `fcn_visibility_clear_and_blocked_points` | `fcn_VGraph_clearAndBlockedPoints` (called by the one above) |

`fcn_algorithm_Astar` never ends when there is no route, and can report a wrong cost (bugs B018 and B019, repaired in the current function).

When the app calls the functions on the right, this folder can move to `Archive/`, where the other old functions are.

## Twenty-two old names of current functions

These 22 files only warn once and call the function under its new name, so that code outside this repo still works. All of them stay in the release BoundedAStar_2026_12_27 and go to `Archive/` at the one after it (Sean, Q057). Sixteen of the functions are in other libraries: five in PlannerTools since 2026-12-26 (W026), and since 2026-12-27 one more there (W032), three in VGraph (W030) and seven in Timespace (W031). The old names of two of these three still take the inputs in the old order.

| Old name | New name |
|---|---|
| `fcn_BoundedAStar_Astar` | `fcn_BoundedAStar_planPathOnGraph` |
| `fcn_BoundedAStar_Astar3d` | `fcn_BoundedAStar_planPathOnGraph3D` |
| `fcn_BoundedAStar_AStarBounded` | `fcn_BoundedAStar_planPath` |
| `fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes` | `fcn_BoundedAStar_planPathThroughPolytopes` |
| `fcn_BoundedAStar_polytopeCalculateDualPerimeters` | `fcn_BoundedAStar_calculateDualPerimeters` |
| `fcn_BoundedAStar_polytopePointGapLocation` | `fcn_BoundedAStar_findGapOfPoint` |
| `fcn_BoundedAStar_checkReachability` | `fcn_PlannerTools_checkReachability` |
| `fcn_BoundedAStar_calculatePointToLineDistSquared` | `fcn_PlannerTools_calculatePointToLineDistSquared` |
| `fcn_BoundedAStar_polytopesNearLine` | `fcn_PlannerTools_polytopesNearLine` |
| `fcn_BoundedAStar_countObstaclesInPath` | `fcn_PlannerTools_countObstaclesInPath` |
| `fcn_Visibility_linePolytopeIntersections` | `fcn_PlannerTools_linePolytopeIntersections` |
| `fcn_BoundedAStar_straightPlanner` | `fcn_PlannerTools_planStraightPath` |
| `fcn_Visibility_3dGraphGlobal` | `fcn_VGraph_3dGraphGlobal` |
| `fcn_Visibility_3dGraphAddPoints` | `fcn_VGraph_3dGraphAddPoints` |
| `fcn_Visibility_3dEdgesThroughObstacles` | `fcn_VGraph_3dEdgesThroughObstacles` |
| `fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons` | `fcn_Timespace_makePolyhedraFromPolygons` |
| `fcn_BoundedAStar_makeFacetsFromVerts` | `fcn_Timespace_makeFacetsFromVerts` |
| `fcn_BoundedAStar_makeTriangularSurfelsFromFacets` | `fcn_Timespace_makeSurfelsFromFacets` |
| `fcn_BoundedAStar_interpolatePolytopesInTime` | `fcn_Timespace_interpolatePolytopesInTime` |
| `fcn_BoundedAStar_interpolateRouteInTime` | `fcn_Timespace_interpolateRouteInTime` |
| `fcn_BoundedAStar_interpolateRouteSpatially` | `fcn_Timespace_interpolateRouteSpatially` |
| `fcn_BoundedAStar_animateTimespacePathPlan` | `fcn_Timespace_animatePathPlan` |
