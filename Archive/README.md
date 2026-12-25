# Archive: old functions waiting for review

These 51 functions were in `Functions/`, nearly all in `Functions/DEPRECATED/`: 23 moved on 2026-12-23, 15 on 2026-12-24 (second table), and 13 more that night (third table). No current code in this repo calls them. They are kept here, off MATLAB's path, until Sean has reviewed each one (Q017, 2026-12-23). Nothing here is deleted before that. Their old tests are beside them.

The "Replaced by" column comes from the names and the deprecation messages; it was not tested.

| Function | Replaced by | Sean's review |
|---|---|---|
| `fcn_BoundedAStar_Astar3dOLD` | `fcn_BoundedAStar_Astar3d` | |
| `fcn_BoundedAStar_AstarOLD` | `fcn_BoundedAStar_Astar` | |
| `fcn_BoundedAStar_convertPolytopetoDedupedPoints` | not known | |
| `fcn_BoundedAStar_generateDilationRobustnessMatrix` | `fcn_VGraph_generateDilationRobustnessMatrix` | |
| `fcn_BoundedAStar_loadTestMap` | `fcn_MapGen_loadTestMap` | |
| `fcn_BoundedAStar_plotPolytopes` | `fcn_MapGen_plotPolytopes` | |
| `fcn_BoundedAStar_polytopeEditingShrinkEvenly` | `fcn_MapGen_polytopesShrinkEvenly` | |
| `fcn_BoundedAStar_polytopesGenerateAllPtsTable` | `fcn_VGraph_polytopesGenerateAllPtsTable` (which adds the start and finish rows) | |
| `fcn_Map_Generation_map_name_to_map` | not known | |
| `fcn_algorithm_greedy_planner` | `fcn_Greedy_greedyPlanner` (Greedy repo; other inputs) | |
| `fcn_convert_polytope_struct_to_deduped_points` | `fcn_BoundedAStar_convertPolytopetoDedupedPoints` (also here) | |
| `fcn_find_edge_weights` | not known | |
| `fcn_general_calculation_euclidean_point_to_point_distance` | MATLAB: `sum((a-b).^2,2).^0.5` | |
| `fcn_polytope_calculation_centroid_and_area` | `fcn_MapGen_polytopeCentroidAndArea` | |
| `fcn_polytope_editing_remove_edge_polytopes` | `fcn_MapGen_polytopesDeleteByAABB` (a guess) | |
| `fcn_polytope_editing_shrink_evenly` | `fcn_MapGen_polytopesShrinkEvenly` | |
| `fcn_polytope_editing_shrink_to_average_max_radius_with_variance` | `fcn_MapGen_polytopesShrinkToRadius` (a guess) | |
| `fcn_polytope_generation_halton_voronoi_tiling` | `fcn_MapGen_haltonVoronoiTiling` | |
| `fcn_polytopes_generate_all_pts_table` | `fcn_VGraph_polytopesGenerateAllPtsTable` | |
| `fcn_util_load_test_map` | `fcn_MapGen_loadTestMap` | |
| `fcn_visibility_graph_3d_add_points` | `fcn_Visibility_3dGraphAddPoints` | |
| `fcn_visibility_graph_add_obstacle` | not known (perhaps in VGraph) | |
| `fcn_visibility_graph_remove_obstacle` | not known (perhaps in VGraph) | |

The old test `script_test_fcn_algorithm_Astar.m` (here too) calls one of these (`fcn_general_calculation_euclidean_point_to_point_distance`), so it no longer runs with the normal path.

## Moved on 2026-12-24

The old bounded planner with everything that only it used, and two old 3D functions. "Known fault" says what the current function repaired and the old one still has.

| Function | Replaced by | Known fault | Sean's review |
|---|---|---|---|
| `fcn_algorithm_setup_bound_Astar_for_tiled_polytopes` | `fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes` (start and finish as [x y]; gives no route from inside an obstacle) | through the next two | |
| `fcn_algorithm_bound_Astar` | `fcn_BoundedAStar_AStarBounded` | through the next one | |
| `fcn_bounding_ellipse_min_perimeter_path` | `fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath` | the planner can miss a route (B017) | |
| `fcn_bounding_ellipse_polytope_bounding_box` | `fcn_BoundedAStar_calculateBoundingEllipsePolytope` | | |
| `fcn_algorithm_straight_planner` | `fcn_BoundedAStar_straightPlanner` | | |
| `fcn_polytope_calculation_polytopes_near_the_line` | `fcn_BoundedAStar_polytopesNearLine` | | |
| `fcn_general_calculation_point_to_line_distances_squared` | `fcn_BoundedAStar_calculatePointToLineDistSquared` | | |
| `fcn_polytope_calculation_dual_perimeters` | `fcn_BoundedAStar_polytopeCalculateDualPerimeters` | | |
| `fcn_polytope_calculation_point_gap_location` | `fcn_BoundedAStar_polytopePointGapLocation` | | |
| `fcn_general_calculation_points_on_lines` | `fcn_VGraph_calculatePointsOnLines` | | |
| `fcn_polytope_calculation_points_in_polytopes` | `fcn_VGraph_polytopePointsInPolytopes` | | |
| `fcn_visibility_line_polytope_intersections` | `fcn_Visibility_linePolytopeIntersections` | | |
| `fcn_visibility_self_blocked_pts` | `fcn_VGraph_selfBlockedPoints` | | |
| `fcn_algorithm_Astar3d` | `fcn_BoundedAStar_Astar3d` | wrong cost with several goals (B015) | |
| `fcn_visibility_graph_3d_global` | `fcn_Visibility_3dGraphGlobal` | can let an edge into an obstacle through a corner (B014) | |

The old script `script_test_3d.m` calls the last two, so it no longer runs with the normal path.

## Moved in the night of 2026-12-24

The last old functions that current scripts still called; the scripts call the replacements now. Here "Replaced by" was tested: the old and the new function gave the same results on the same inputs, except where a note says otherwise.

| Function | Replaced by | Note | Sean's review |
|---|---|---|---|
| `fcn_BoundedAStar_greedyPlanner` | `fcn_Greedy_greedyPlanner` (Greedy repo; other inputs) | not compared | |
| `fcn_BoundedAStar_polytopePointsInPolytopes` | `fcn_VGraph_polytopePointsInPolytopes` | the old one counts points on an edge as inside even when told not to | |
| `fcn_algorithm_create_phantom_goal` | `fcn_BoundedAStar_createPhantomGoal` | | |
| `fcn_general_calculation_count_obs_in_path` | `fcn_BoundedAStar_countObstaclesInPath` | | |
| `fcn_interpolate_polytopes_in_time` | `fcn_BoundedAStar_interpolatePolytopesInTime` | | |
| `fcn_interpolate_route_in_time` | `fcn_BoundedAStar_interpolateRouteInTime` | | |
| `fcn_interpolate_route_spatially` | `fcn_BoundedAStar_interpolateRouteSpatially` | the new one takes only x and y; the old one ignored other columns | |
| `fcn_make_facets_from_verts` | `fcn_BoundedAStar_makeFacetsFromVerts` | | |
| `fcn_make_potential_field_weight_matrix` | `fcn_BoundedAStar_makePotentialFieldWeightMatrix` | | |
| `fcn_make_timespace_polyhedra_from_polygons` | `fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons` | | |
| `fcn_make_triangular_surfels_from_facets` | `fcn_BoundedAStar_makeTriangularSurfelsFromFacets` | | |
| `fcn_plot_polytopes` | `fcn_MapGen_plotPolytopes` (other inputs) | the same picture; the new one also writes axis labels | |
| `fcn_animate_timespace_path_plan` | `fcn_BoundedAStar_animateTimespacePathPlan` | compared by reading only: the same steps | |

With them came the two scripts of `Functions/OLD_code/` and three old tests. Six old functions stay in `Functions/DEPRECATED/`, because an app needs them; the README there says which.

## BoundaryXP: moved on 2026-12-25

BoundaryXP has a repo of its own (Sean, D009). The 27 files left of it here are in `BoundaryXP/` (Sean, Q039): its demo and README, 14 wind map files and 11 test cases. Whether that repo has copies of them was not checked, so look before anything is deleted. The demo does not run from here: it lists folders that no longer exist.
