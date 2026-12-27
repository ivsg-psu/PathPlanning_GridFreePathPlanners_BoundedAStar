# Archive: old code and data, and what replaced the old functions

**The 51 old functions in the three tables below are not here anymore.** They were removed on 2026-12-26, with their 12 old tests, right after the release BoundedAStar_2026_12_26, which still has them, as does git's history (Sean, Q054; W033). No code in this repo called them. The tables stay, so that older code can find what to use instead.

The "Replaced by" column comes from the names and the deprecation messages; it was not tested. Every replacement named `fcn_VGraph_` or `fcn_MapGen_` exists in the releases installed on 2026-12-25.

| Function | Replaced by | Sean's review |
|---|---|---|
| `fcn_BoundedAStar_Astar3dOLD` | `fcn_BoundedAStar_planPathOnGraph3D` | |
| `fcn_BoundedAStar_AstarOLD` | `fcn_BoundedAStar_planPathOnGraph` | |
| `fcn_BoundedAStar_convertPolytopetoDedupedPoints` | `fcn_VGraph_convertPolytopetoDedupedPoints` | |
| `fcn_BoundedAStar_generateDilationRobustnessMatrix` | `fcn_VGraph_generateDilationRobustnessMatrix` | |
| `fcn_BoundedAStar_loadTestMap` | `fcn_MapGen_loadTestMap` | |
| `fcn_BoundedAStar_plotPolytopes` | `fcn_MapGen_plotPolytopes` | |
| `fcn_BoundedAStar_polytopeEditingShrinkEvenly` | `fcn_MapGen_polytopesShrinkEvenly` | |
| `fcn_BoundedAStar_polytopesGenerateAllPtsTable` | `fcn_VGraph_polytopesGenerateAllPtsTable` (which adds the start and finish rows) | |
| `fcn_Map_Generation_map_name_to_map` | `fcn_MapGen_generatePolysFromName` | |
| `fcn_algorithm_greedy_planner` | `fcn_Greedy_greedyPlanner` (Greedy repo; other inputs) | |
| `fcn_convert_polytope_struct_to_deduped_points` | `fcn_VGraph_convertPolytopetoDedupedPoints` | |
| `fcn_find_edge_weights` | `fcn_VGraph_findEdgeWeights` | |
| `fcn_general_calculation_euclidean_point_to_point_distance` | MATLAB: `sum((a-b).^2,2).^0.5` | |
| `fcn_polytope_calculation_centroid_and_area` | `fcn_MapGen_polytopeCentroidAndArea` | |
| `fcn_polytope_editing_remove_edge_polytopes` | `fcn_MapGen_polytopesDeleteByAABB` (a guess) | |
| `fcn_polytope_editing_shrink_evenly` | `fcn_MapGen_polytopesShrinkEvenly` | |
| `fcn_polytope_editing_shrink_to_average_max_radius_with_variance` | `fcn_MapGen_polytopesShrinkToRadius` (a guess) | |
| `fcn_polytope_generation_halton_voronoi_tiling` | `fcn_MapGen_haltonVoronoiTiling` | |
| `fcn_polytopes_generate_all_pts_table` | `fcn_VGraph_polytopesGenerateAllPtsTable` | |
| `fcn_util_load_test_map` | `fcn_MapGen_loadTestMap` | |
| `fcn_visibility_graph_3d_add_points` | `fcn_VGraph_3dGraphAddPoints` (other inputs) | |
| `fcn_visibility_graph_add_obstacle` | `fcn_VGraph_addObstacle` | |
| `fcn_visibility_graph_remove_obstacle` | `fcn_VGraph_removeObstacle` | |

## Moved on 2026-12-24

The old bounded planner with everything that only it used, and two old 3D functions. "Known fault" says what the current function repaired and the old one still has.

| Function | Replaced by | Known fault | Sean's review |
|---|---|---|---|
| `fcn_algorithm_setup_bound_Astar_for_tiled_polytopes` | `fcn_BoundedAStar_planPathThroughPolytopes` (start and finish as [x y]; gives no route from inside an obstacle) | through the next two | |
| `fcn_algorithm_bound_Astar` | `fcn_BoundedAStar_planPath` | through the next one | |
| `fcn_bounding_ellipse_min_perimeter_path` | `fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath` | the planner can miss a route (B017) | |
| `fcn_bounding_ellipse_polytope_bounding_box` | `fcn_BoundedAStar_calculateBoundingEllipsePolytope` | | |
| `fcn_algorithm_straight_planner` | `fcn_PlannerTools_planStraightPath` | | |
| `fcn_polytope_calculation_polytopes_near_the_line` | `fcn_PlannerTools_polytopesNearLine` | | |
| `fcn_general_calculation_point_to_line_distances_squared` | `fcn_PlannerTools_calculatePointToLineDistSquared` | | |
| `fcn_polytope_calculation_dual_perimeters` | `fcn_BoundedAStar_calculateDualPerimeters` | | |
| `fcn_polytope_calculation_point_gap_location` | `fcn_BoundedAStar_findGapOfPoint` | | |
| `fcn_general_calculation_points_on_lines` | `fcn_VGraph_calculatePointsOnLines` | | |
| `fcn_polytope_calculation_points_in_polytopes` | `fcn_VGraph_polytopePointsInPolytopes` | | |
| `fcn_visibility_line_polytope_intersections` | `fcn_PlannerTools_linePolytopeIntersections` | | |
| `fcn_visibility_self_blocked_pts` | `fcn_VGraph_selfBlockedPoints` | | |
| `fcn_algorithm_Astar3d` | `fcn_BoundedAStar_planPathOnGraph3D` | wrong cost with several goals (B015) | |
| `fcn_visibility_graph_3d_global` | `fcn_VGraph_3dGraphGlobal` (other inputs) | can let an edge into an obstacle through a corner (B014) | |

## Moved in the night of 2026-12-24

The last old functions that current scripts still called; the scripts call the replacements now. Here "Replaced by" was tested with the names of that day; those with `fcn_Timespace_` had the names in `Timespace/README.md`. The old and the new function gave the same results on the same inputs, except where a note says otherwise.

| Function | Replaced by | Note | Sean's review |
|---|---|---|---|
| `fcn_BoundedAStar_greedyPlanner` | `fcn_Greedy_greedyPlanner` (Greedy repo; other inputs) | not compared | |
| `fcn_BoundedAStar_polytopePointsInPolytopes` | `fcn_VGraph_polytopePointsInPolytopes` | the old one counts points on an edge as inside even when told not to | |
| `fcn_algorithm_create_phantom_goal` | `fcn_BoundedAStar_createPhantomGoal` | | |
| `fcn_general_calculation_count_obs_in_path` | `fcn_PlannerTools_countObstaclesInPath` | | |
| `fcn_interpolate_polytopes_in_time` | `fcn_Timespace_interpolatePolytopesInTime` | | |
| `fcn_interpolate_route_in_time` | `fcn_Timespace_interpolateRouteInTime` | | |
| `fcn_interpolate_route_spatially` | `fcn_Timespace_interpolateRouteSpatially` | the new one takes only x and y; the old one ignored other columns | |
| `fcn_make_facets_from_verts` | `fcn_Timespace_makeFacetsFromVerts` | | |
| `fcn_make_potential_field_weight_matrix` | `fcn_BoundedAStar_makePotentialFieldWeightMatrix` | | |
| `fcn_make_timespace_polyhedra_from_polygons` | `fcn_Timespace_makePolyhedraFromPolygons` | | |
| `fcn_make_triangular_surfels_from_facets` | `fcn_Timespace_makeSurfelsFromFacets` | | |
| `fcn_plot_polytopes` | `fcn_MapGen_plotPolytopes` (other inputs) | the same picture; the new one also writes axis labels | |
| `fcn_animate_timespace_path_plan` | `fcn_Timespace_animatePathPlan` | compared by reading only: the same steps | |

Six old functions stay in `Functions/DEPRECATED/`, because an app needs them; the README there says which.

## BoundaryXP: moved on 2026-12-25

BoundaryXP has a repo of its own (Sean, D009). The 27 files left of it here are in `BoundaryXP/` (Sean, Q039): its demo and README, 14 wind map files and 11 test cases. Whether that repo has copies of them was not checked, so look before anything is deleted. The demo does not run from here: it lists folders that no longer exist.

## Unused data: moved on 2026-12-25

24 files in `UnusedData/` that no code here uses (Sean, Q043). Compared with the libraries installed that day:

| Files | What they are |
|---|---|
| `Polytope_Maps/map_idx_1` to `map_idx_9` (`.mat` and `.png`) | nine maps, added by Kaelea Hayes on 2025-08-21. The obstacles of 2, 3, 4, 5, 6 and 8 are the same as in MapGen's maps of those numbers; 4, 5 and 6 have other starts and finishes. The shapes of 1, 7 and 9 differ from MapGen's |
| `Data/DATA_fcn_VGraph_…` (2) and `Data/DATA_testing_fcn_VGraph_findEdgeWeights.mat` | exact copies of files in the VGraph library |
| `Data/DATA_fcn_Visibility_…` (2) | 10 obstacles each; not in any installed library |
| `Data/matlab_workspace.mat` | a saved workspace about growing a region under wind; origin not known |

## A study: moved on 2026-12-25

`script_study_planning_performed_on_drawn_map.m` calls `script_ui_manuallyDefineMapLayers`, which exists nowhere, so it cannot run (Sean, Q044).

## What was left in `Functions/ToAStar/`: moved on 2026-12-26

The A\* search is in the AStar library since 2026-12-24, so the folder was emptied. The three functions that call that library are in `Functions/`. The rest is here:

| Folder | What | Why it is not needed |
|---|---|---|
| `AStarExtras/` | `fcn_BoundedAStar_createPhantomGoal` and its test | the planners take several finishes at once now. The last study that used it gives the same route without it (compared on 4 and 6 obstacles) |
| `AStarExtras/` | `fcn_BoundedAStar_makePotentialFieldWeightMatrix` and its test | nothing calls it; its field is written into the code, so it is an example more than a tool |
| `OldDemos/` | `script_demo_fcn_BoundedAStar_Astar` and `..._Astar3d` | the demos in `DemoScripts/` took their place |

Files of another university's planning course were in that folder too (a web page, three PDFs, a zip of 24 MB). They are not in the repo anymore, except in its history; Sean Brennan has them (Q053).

Two unused pictures and an old test log joined `UnusedData/` the same day, and `threadpulling_polytopes.mat` on 2026-12-27.

## Five shared functions: moved on 2026-12-26

In `PlannerHelpers/`, with their tests and one data file. They live in the PlannerTools library now (Sean, Q046 and Q048; W026); its first release has them under the names in the README there. Old and new were run on the same inputs, at every call of the function tests and the studies: each answer that the code here uses was the same.

## The medial-axis planner: moved on 2026-12-26

In `MedialPlanner/`: 11 functions with their tests. They live in the MedialAxis library now, under the same names (Sean, Q045 and Q052; W031). Old and new were run on the same inputs at all 120 calls of the function tests and the studies: 118 gave the same, and two replans leave out one point, just ahead of the vehicle in the corridor reported blocked. The README there says what the old copies still get wrong.

## The straight planner and the 3D visibility functions: moved on 2026-12-27

In `StraightPlanner/`, one function that is in the PlannerTools library now (Sean, Q051; W032). In `Visibility3D/`, three that are in the VGraph library now (Sean, Q045; W030). Both with their tests, and a README each that says what the old copies still get wrong. Old and new were run on the same inputs at all 586 calls of the function tests, demos and studies: 585 gave the same, up to rounding; one is an error now, on purpose.

## The timespace functions: moved on 2026-12-27

In `Timespace/`: seven functions with their tests. They live in the Timespace library now, under new names (Sean, Q045 and Q052; W031). Old and new were run on the same inputs at all 76 calls of the function tests and the studies: 62 gave the same, and 14 differ where Timespace repaired a fault. The README there says what the old copies still get wrong.
