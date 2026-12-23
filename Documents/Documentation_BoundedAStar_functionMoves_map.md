# Function map of BoundedAStar (generated, do not edit by hand)

Made from the code by `claudeRun_w004DependencyMap.m`; how it works is in `Documentation_BoundedAStar_functionMoves.md`, section 2. Run it again after a move and compare with git.

Files read: 178. Caller-callee pairs: 671. "(text)" marks a name found only inside quotes, such as a warning. "missing" means neither this repo nor the six installed libraries has it.

## Functions

**`fcn_BoundedAStar_AStarBounded`**
- calls: `fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath`, `fcn_BoundedAStar_calculateBoundingEllipsePolytope`, `fcn_BoundedAStar_polytopesNearLine`, `fcn_BoundedAStar_straightPlanner`, `fcn_DebugTools_checkInputsToFunctions`, `fcn_MapGen_plotPolytopes`, `fcn_VGraph_clearAndBlockedPoints`, `fcn_VGraph_selfBlockedPoints`, `fcn_Visibility_linePolytopeIntersections`
- called by: `fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes`, `fcn_algorithm_bound_Astar` (text), `script_test_fcn_BoundedAStar_AStarBounded`

**`fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes`**
- calls: `fcn_BoundedAStar_AStarBounded`, `fcn_BoundedAStar_polytopePointGapLocation`, `fcn_BoundedAStar_polytopePointsInPolytopes`, `fcn_MapGen_plotPolytopes`, `fcn_VGraph_polytopesGenerateAllPtsTable`
- called by: `fcn_algorithm_setup_bound_Astar_for_tiled_polytopes` (text), `script_basic_map_gen_and_path_planning`, `script_generate_through_at_vertices_data`, `script_planning_performed_at_multiple_costs`, `script_repeated_basic_map_gen_and_path_planning`, `script_test_fcn_BoundedAStar_AstarBoundedSetupForTiledPolytopes`, `script_test_linear_occupancy`

**`fcn_BoundedAStar_calculateBoundingEllipsePolytope`**
- calls: `fcn_DebugTools_checkInputsToFunctions`, `fcn_MapGen_plotPolytopes`
- called by: `fcn_BoundedAStar_AStarBounded`, `fcn_bounding_ellipse_polytope_bounding_box` (text), `script_Path_Planning_testing`, `script_test_fcn_BoundedAStar_calculateBoundingEllipsePolytope`

## Functions/DEPRECATED

**`fcn_BoundedAStar_Astar3dOLD`**
- calls: nothing
- called by: nothing

**`fcn_BoundedAStar_AstarOLD`**
- calls: nothing
- called by: nothing

**`fcn_BoundedAStar_convertPolytopetoDedupedPoints`**
- calls: `fcn_DebugTools_checkInputsToFunctions`
- called by: `script_test_fcn_BoundedAStar_convertPolytopetoDedupedPoints`

**`fcn_BoundedAStar_generateDilationRobustnessMatrix`**
- calls: `fcn_MapGen_plotPolytopes`, `fcn_Visibility_plotVGraph` (missing), `fcn_geometry_findPolytopeOrientations`, `fcn_plotRoad_plotXYI`, `fcn_plotRoad_reduceColorMap`
- called by: `fcn_algorithm_generate_dilation_robustness_matrix` (text), `script_test_fcn_BoundedAStar_generateDilationRobustnessMatrix`

**`fcn_BoundedAStar_greedyPlanner`**
- calls: `fcn_DebugTools_checkInputsToFunctions`, `fcn_MapGen_plotPolytopes`
- called by: `fcn_algorithm_greedy_planner` (text), `script_test_fcn_BoundedAStar_countObstaclesInPath`, `script_test_fcn_BoundedAStar_greedyPlanner`

**`fcn_BoundedAStar_loadTestMap`**
- calls: `fcn_MapGen_generatePolysFromVoronoiAABBWithTiling`, `fcn_MapGen_plotPolytopes`, `fcn_MapGen_polytopesFillFieldsFromVertices`, `fcn_MapGen_polytopesShrinkToRadius`
- called by: `fcn_util_load_test_map` (text), `script_test_fcn_BoundedAStar_loadTestMap`

**`fcn_BoundedAStar_plotPolytopes`**
- calls: nothing
- called by: nothing

**`fcn_BoundedAStar_polytopeEditingShrinkEvenly`**
- calls: `fcn_MapGen_polytopeCentroidAndArea`
- called by: nothing

**`fcn_BoundedAStar_polytopePointsInPolytopes`**
- calls: `fcn_DebugTools_checkInputsToFunctions`, `fcn_MapGen_plotPolytopes`
- called by: `fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes`, `fcn_polytope_calculation_points_in_polytopes` (text), `script_test_fcn_BoundedAStar_polytopePointsInPolytopes`

**`fcn_BoundedAStar_polytopesGenerateAllPtsTable`**
- calls: `fcn_DebugTools_checkInputsToFunctions`
- called by: `fcn_polytopes_generate_all_pts_table` (text), `script_test_fcn_BoundedAStar_polytopesGenerateAllPtsTable`

**`fcn_Map_Generation_map_name_to_map`**
- calls: `fcn_plot_polytopes`, `fcn_polytope_editing_remove_edge_polytopes`, `fcn_polytope_editing_shrink_to_average_max_radius_with_variance`, `fcn_polytope_generation_halton_voronoi_tiling`
- called by: nothing

**`fcn_algorithm_Astar`**
- calls: nothing
- called by: `app_gui_cost_function_tuning_front_end.mlapp`, `fcn_MedialAxis_generateAltRoutesFromNode`, `fcn_MedialAxis_plannerWrapper`, `fcn_MedialAxis_replanWrapper`, `script_animate_dilation_replan`, `script_test_alternate_path_generation`, `script_test_fcn_algorithm_Astar`, `script_test_polytope_canyon`, `script_test_polytope_canyon_corridor_width_incentive_weighting`, `script_test_polytope_canyon_replan`, `script_test_polytope_canyon_replan_with_dilation`, `script_test_vgraph_compression`, `script_test_voronoi_planning`, `script_test_voronoi_planning_alt_paths`, `script_test_voronoi_planning_alt_paths_from_node`, `script_test_voronoi_planning_alt_paths_local`, `script_test_voronoi_planning_hill`

**`fcn_algorithm_Astar3d`**
- calls: nothing
- called by: `script_test_3d`, `script_test_3d_polytope_multiple`, `script_test_3d_polytope_multiple_goal_sorting_heuristic`, `script_test_3d_polytope_multiple_threadpulling`, `script_test_3d_rectangle`, `script_test_potential_field_hybrid`, `script_test_potential_field_hybrid_small`

**`fcn_algorithm_bound_Astar`**
- calls: `fcn_algorithm_straight_planner`, `fcn_bounding_ellipse_min_perimeter_path`, `fcn_bounding_ellipse_polytope_bounding_box`, `fcn_polytope_calculation_polytopes_near_the_line`, `fcn_visibility_clear_and_blocked_points`, `fcn_visibility_line_polytope_intersections`, `fcn_visibility_self_blocked_pts`
- called by: `fcn_algorithm_setup_bound_Astar_for_tiled_polytopes`

**`fcn_algorithm_create_phantom_goal`**
- calls: nothing
- called by: `script_test_3d_polytope_multiple`

**`fcn_algorithm_generate_cost_graph`**
- calls: nothing
- called by: `app_gui_cost_function_tuning_front_end.mlapp`, `script_test_3d`, `script_test_fcn_algorithm_Astar`

**`fcn_algorithm_generate_dilation_robustness_matrix`**
- calls: nothing
- called by: `app_gui_cost_function_tuning_front_end.mlapp`, `script_fcn_algorithm_generate_dilation_robustness_matrix`

**`fcn_algorithm_greedy_planner`**
- calls: nothing
- called by: `script_test_fcn_algorithm_greedy_planner`

**`fcn_algorithm_setup_bound_Astar_for_tiled_polytopes`**
- calls: `fcn_algorithm_bound_Astar`, `fcn_polytope_calculation_point_gap_location`, `fcn_polytope_calculation_points_in_polytopes`
- called by: `script_Path_Planning_testing`, `script_basic_map_gen_and_path_planning_starting_in_obstacle`, `script_planning_performed_on_drawn_map`, `script_test_concave_visibility_and_planning`

**`fcn_algorithm_straight_planner`**
- calls: `fcn_geometry_findIntersectionOfSegments`, `fcn_plot_polytopes`, `fcn_polytope_calculation_polytopes_near_the_line`
- called by: `fcn_algorithm_bound_Astar`

**`fcn_bounding_ellipse_min_perimeter_path`**
- calls: `fcn_polytope_calculation_dual_perimeters`
- called by: `fcn_algorithm_bound_Astar`

**`fcn_bounding_ellipse_polytope_bounding_box`**
- calls: nothing
- called by: `fcn_algorithm_bound_Astar`

**`fcn_check_reachability`**
- calls: nothing
- called by: `app_gui_cost_function_tuning_front_end.mlapp`, `script_test_3d`

**`fcn_convert_polytope_struct_to_deduped_points`**
- calls: nothing
- called by: `script_test_fcn_convert_polytope_struct_to_deduped_points`, `script_test_fcn_find_edge_weights`

**`fcn_find_edge_weights`**
- calls: `fcn_visibility_clear_and_blocked_points_global`
- called by: `script_test_fcn_find_edge_weights`

**`fcn_general_calculation_count_obs_in_path`**
- calls: nothing
- called by: `script_generate_through_at_vertices_data`

**`fcn_general_calculation_euclidean_point_to_point_distance`**
- calls: nothing
- called by: `fcn_polytope_editing_shrink_to_average_max_radius_with_variance`, `fcn_polytope_generation_halton_voronoi_tiling`, `script_test_fcn_algorithm_Astar`

**`fcn_general_calculation_point_to_line_distances_squared`**
- calls: nothing
- called by: `fcn_polytope_calculation_polytopes_near_the_line`

**`fcn_general_calculation_points_on_lines`**
- calls: nothing
- called by: `fcn_polytope_calculation_point_gap_location`

**`fcn_interpolate_polytopes_in_time`**
- calls: nothing
- called by: `fcn_visibility_graph_3d_global`, `script_demo_fcn_BoundedAStar_Astar3d`, `script_test_3d`, `script_test_3d_polytope_multiple`, `script_test_3d_polytope_multiple_goal_sorting_heuristic`, `script_test_3d_polytope_multiple_threadpulling`, `script_test_3d_rectangle`, `script_test_potential_field_hybrid`, `script_test_potential_field_hybrid_small`

**`fcn_interpolate_route_in_time`**
- calls: nothing
- called by: `script_demo_fcn_BoundedAStar_Astar3d`, `script_test_3d`, `script_test_3d_polytope_multiple`, `script_test_3d_polytope_multiple_goal_sorting_heuristic`, `script_test_3d_polytope_multiple_threadpulling`, `script_test_3d_rectangle`, `script_test_fcn_BoundedAStar_interpolatePolytopesInTime`, `script_test_potential_field_hybrid`, `script_test_potential_field_hybrid_small`

**`fcn_interpolate_route_spatially`**
- calls: nothing
- called by: `script_animate_dilation_replan`, `script_test_fcn_interpolate_route_spatially`

**`fcn_make_facets_from_verts`**
- calls: nothing
- called by: `script_test_3d_polytope_multiple_goal_sorting_heuristic`, `script_test_3d_rectangle`, `script_test_fcn_BoundedAStar_createPhantomGoal`, `script_test_potential_field_hybrid`, `script_test_potential_field_hybrid_small`

**`fcn_make_potential_field_weight_matrix`**
- calls: nothing
- called by: `script_test_fcn_make_potential_field_weight_matrix`

**`fcn_make_timespace_polyhedra_from_polygons`**
- calls: nothing
- called by: `script_test_3d_polytope_multiple_goal_sorting_heuristic`, `script_test_fcn_BoundedAStar_createPhantomGoal`, `script_test_potential_field_hybrid`

**`fcn_make_triangular_surfels_from_facets`**
- calls: nothing
- called by: `script_test_3d_polytope_multiple_goal_sorting_heuristic`, `script_test_3d_polytope_multiple_threadpulling`, `script_test_3d_rectangle`, `script_test_fcn_BoundedAStar_createPhantomGoal`, `script_test_potential_field_hybrid`, `script_test_potential_field_hybrid_small`

**`fcn_plot_polytopes`**
- calls: nothing
- called by: `fcn_Map_Generation_map_name_to_map`, `fcn_algorithm_straight_planner`, `script_basic_map_gen_and_path_planning_starting_in_obstacle`, `script_test_concave_visibility_and_planning`, `script_test_fcn_algorithm_Astar`, `script_test_fcn_algorithm_greedy_planner`, `script_test_fcn_convert_polytope_struct_to_deduped_points`, `script_test_fcn_find_edge_weights`, `script_test_linear_occupancy`, `script_test_voronoi_compare_vgraph_corridor_width`, `script_test_voronoi_planning`

**`fcn_polytope_calculation_centroid_and_area`**
- calls: nothing
- called by: `fcn_polytope_editing_shrink_evenly`, `fcn_polytope_generation_halton_voronoi_tiling`

**`fcn_polytope_calculation_dual_perimeters`**
- calls: `fcn_polytope_calculation_point_gap_location`
- called by: `fcn_bounding_ellipse_min_perimeter_path`

**`fcn_polytope_calculation_point_gap_location`**
- calls: `fcn_general_calculation_points_on_lines`
- called by: `fcn_algorithm_setup_bound_Astar_for_tiled_polytopes`, `fcn_polytope_calculation_dual_perimeters`

**`fcn_polytope_calculation_points_in_polytopes`**
- calls: nothing
- called by: `fcn_algorithm_setup_bound_Astar_for_tiled_polytopes`

**`fcn_polytope_calculation_polytopes_near_the_line`**
- calls: `fcn_general_calculation_point_to_line_distances_squared`
- called by: `fcn_algorithm_bound_Astar`, `fcn_algorithm_straight_planner`

**`fcn_polytope_editing_remove_edge_polytopes`**
- calls: nothing
- called by: `fcn_Map_Generation_map_name_to_map`

**`fcn_polytope_editing_shrink_evenly`**
- calls: `fcn_polytope_calculation_centroid_and_area`
- called by: nothing

**`fcn_polytope_editing_shrink_to_average_max_radius_with_variance`**
- calls: `fcn_general_calculation_euclidean_point_to_point_distance`
- called by: `fcn_Map_Generation_map_name_to_map`

**`fcn_polytope_generation_halton_voronoi_tiling`**
- calls: `fcn_general_calculation_euclidean_point_to_point_distance`, `fcn_polytope_calculation_centroid_and_area`
- called by: `fcn_Map_Generation_map_name_to_map`

**`fcn_polytopes_generate_all_pts_table`**
- calls: nothing
- called by: nothing

**`fcn_util_load_test_map`**
- calls: `fcn_MapGen_fillPolytopeFieldsFromVertices`, `fcn_MapGen_generatePolysFromVoronoiAABBWithTiling`, `fcn_MapGen_polytopesShrinkToRadius`
- called by: nothing

**`fcn_visibility_clear_and_blocked_points`**
- calls: nothing
- called by: `fcn_algorithm_bound_Astar`, `fcn_visibility_clear_and_blocked_points_global`, `fcn_visibility_graph_add_obstacle`, `fcn_visibility_graph_remove_obstacle`

**`fcn_visibility_clear_and_blocked_points_global`**
- calls: `fcn_visibility_clear_and_blocked_points`
- called by: `app_gui_cost_function_tuning_front_end.mlapp`, `fcn_find_edge_weights`, `script_test_fcn_algorithm_Astar`, `script_test_fcn_algorithm_greedy_planner`

**`fcn_visibility_graph_3d_add_points`**
- calls: `TriangleRayIntersection`, `fcn_visibility_graph_3d_global`
- called by: nothing

**`fcn_visibility_graph_3d_global`**
- calls: `TriangleRayIntersection`, `fcn_interpolate_polytopes_in_time`
- called by: `fcn_visibility_graph_3d_add_points`, `script_demo_fcn_BoundedAStar_Astar3d`, `script_test_3d`, `script_test_3d_polytope_multiple_goal_sorting_heuristic`, `script_test_3d_polytope_multiple_threadpulling`, `script_test_3d_rectangle`, `script_test_potential_field_hybrid`, `script_test_potential_field_hybrid_small`

**`fcn_visibility_graph_add_obstacle`**
- calls: `fcn_MapGen_isCrossingAABB`, `fcn_visibility_clear_and_blocked_points`
- called by: nothing

**`fcn_visibility_graph_remove_obstacle`**
- calls: `fcn_MapGen_isCrossingAABB`, `fcn_visibility_clear_and_blocked_points`
- called by: nothing

**`fcn_visibility_line_polytope_intersections`**
- calls: nothing
- called by: `fcn_algorithm_bound_Astar`

**`fcn_visibility_self_blocked_pts`**
- calls: nothing
- called by: `fcn_algorithm_bound_Astar`

## Functions/ToAstar

**`fcn_BoundedAStar_Astar`**
- calls: `fcn_DebugTools_checkInputsToFunctions`, `fcn_MapGen_plotPolytopes`
- called by: `fcn_algorithm_Astar` (text), `script_demo_fcn_BoundedAStar_Astar`, `script_test_fcn_BoundedAStar_Astar`

**`fcn_BoundedAStar_Astar3d`**
- calls: `fcn_DebugTools_checkInputsToFunctions`
- called by: `fcn_algorithm_Astar3d` (text), `script_demo_fcn_BoundedAStar_Astar3d`, `script_test_3d_polytope`, `script_test_fcn_BoundedAStar_Astar3d`, `script_test_fcn_BoundedAStar_animateTimespacePathPlan`

**`fcn_BoundedAStar_createPhantomGoal`**
- calls: `fcn_DebugTools_checkInputsToFunctions`
- called by: `fcn_algorithm_create_phantom_goal` (text), `script_test_fcn_BoundedAStar_createPhantomGoal`

**`fcn_BoundedAStar_generateCostGraph`**
- calls: `fcn_DebugTools_checkInputsToFunctions`
- called by: `script_animate_dilation_replan`, `script_demo_fcn_BoundedAStar_Astar`, `script_demo_fcn_BoundedAStar_Astar3d`, `script_test_3d_polytope`, `script_test_3d_polytope_multiple`, `script_test_3d_polytope_multiple_goal_sorting_heuristic`, `script_test_3d_polytope_multiple_threadpulling`, `script_test_3d_rectangle`, `script_test_alternate_path_generation`, `script_test_fcn_BoundedAStar_Astar`, `script_test_fcn_BoundedAStar_Astar3d`, `script_test_fcn_BoundedAStar_animateTimespacePathPlan`, `script_test_fcn_BoundedAStar_createPhantomGoal`, `script_test_fcn_BoundedAStar_generateCostGraph`, `script_test_polytope_canyon`, `script_test_polytope_canyon_corridor_width_incentive_weighting`, `script_test_polytope_canyon_replan`, `script_test_polytope_canyon_replan_with_dilation`, `script_test_vgraph_compression`

**`fcn_BoundedAStar_makePotentialFieldWeightMatrix`**
- calls: nothing
- called by: `fcn_make_potential_field_weight_matrix` (text)

## Functions/ToMedialPlanner

**`fcn_MedialAxis_addCostsToTriangleChains`**
- calls: nothing
- called by: `fcn_MedialAxis_plannerWrapper`, `script_test_voronoi_compare_vgraph_corridor_width`, `script_test_voronoi_planning`, `script_test_voronoi_planning_alt_paths`, `script_test_voronoi_planning_alt_paths_from_node`, `script_test_voronoi_planning_alt_paths_local`

**`fcn_MedialAxis_addPointToAdjacencyMatrixAndTriangleChains`**
- calls: nothing
- called by: `fcn_MedialAxis_plannerWrapper`, `fcn_MedialAxis_replanWrapper`, `script_test_voronoi_planning`, `script_test_voronoi_planning_alt_paths`, `script_test_voronoi_planning_alt_paths_from_node`, `script_test_voronoi_planning_alt_paths_local`

**`fcn_MedialAxis_generateAltRoutesFromNode`**
- calls: `fcn_BoundedAStar_checkReachability`, `fcn_MedialAxis_makeCostGraphAndAllPoints`, `fcn_MedialAxis_processRoute`, `fcn_algorithm_Astar`
- called by: `script_test_voronoi_planning_alt_paths_from_node`

**`fcn_MedialAxis_makeAdjacencyMatrixAndTriangleChains`**
- calls: `fcn_MapGen_increasePolytopeVertexCount` (missing)
- called by: `fcn_MedialAxis_plannerWrapper`, `script_test_voronoi_compare_vgraph_corridor_width`, `script_test_voronoi_planning`, `script_test_voronoi_planning_alt_paths`, `script_test_voronoi_planning_alt_paths_from_node`, `script_test_voronoi_planning_alt_paths_local`

**`fcn_MedialAxis_makeCostGraphAndAllPoints`**
- calls: nothing
- called by: `fcn_MedialAxis_generateAltRoutesFromNode`, `fcn_MedialAxis_plannerWrapper`, `fcn_MedialAxis_replanWrapper`, `script_test_voronoi_planning`, `script_test_voronoi_planning_alt_paths`, `script_test_voronoi_planning_alt_paths_from_node`, `script_test_voronoi_planning_alt_paths_local`

**`fcn_MedialAxis_plannerWrapper`**
- calls: `fcn_BoundedAStar_checkReachability`, `fcn_MapGen_polytopesFillFieldsFromVertices`, `fcn_MedialAxis_addCostsToTriangleChains`, `fcn_MedialAxis_addPointToAdjacencyMatrixAndTriangleChains`, `fcn_MedialAxis_makeAdjacencyMatrixAndTriangleChains`, `fcn_MedialAxis_makeCostGraphAndAllPoints`, `fcn_MedialAxis_processRoute`, `fcn_MedialAxis_pruneGraph`, `fcn_algorithm_Astar`
- called by: `fcn_MedialAxis_replanWrapper` (text), `script_test_voronoi_planning_interface`

**`fcn_MedialAxis_processRoute`**
- calls: nothing
- called by: `fcn_MedialAxis_generateAltRoutesFromNode`, `fcn_MedialAxis_plannerWrapper`, `fcn_MedialAxis_replanWrapper`, `script_test_voronoi_planning`, `script_test_voronoi_planning_alt_paths`, `script_test_voronoi_planning_alt_paths_from_node`, `script_test_voronoi_planning_alt_paths_local`

**`fcn_MedialAxis_pruneGraph`**
- calls: `fcn_MedialAxis_removeDeadEnds`, `fcn_MedialAxis_removeThroughNodes`
- called by: `fcn_MedialAxis_plannerWrapper`, `script_test_voronoi_compare_vgraph_corridor_width`, `script_test_voronoi_planning`, `script_test_voronoi_planning_alt_paths`, `script_test_voronoi_planning_alt_paths_from_node`, `script_test_voronoi_planning_alt_paths_local`

**`fcn_MedialAxis_removeDeadEnds`**
- calls: nothing
- called by: `fcn_MedialAxis_pruneGraph`

**`fcn_MedialAxis_removeThroughNodes`**
- calls: nothing
- called by: `fcn_MedialAxis_pruneGraph`

**`fcn_MedialAxis_replanWrapper`**
- calls: `fcn_BoundedAStar_checkReachability`, `fcn_MedialAxis_addPointToAdjacencyMatrixAndTriangleChains`, `fcn_MedialAxis_makeCostGraphAndAllPoints`, `fcn_MedialAxis_processRoute`, `fcn_algorithm_Astar`
- called by: `script_test_voronoi_planning_interface`

## Functions/ToStraightPlanner

**`fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath`**
- calls: `fcn_BoundedAStar_polytopeCalculateDualPerimeters`, `fcn_DebugTools_checkInputsToFunctions`
- called by: `fcn_BoundedAStar_AStarBounded`, `fcn_bounding_ellipse_min_perimeter_path` (text), `script_Path_Planning_testing`, `script_test_fcn_BoundedAStar_calculateBoundingEllipseMinPerimPa`

**`fcn_BoundedAStar_calculatePointToLineDistSquared`**
- calls: nothing
- called by: `fcn_BoundedAStar_polytopesNearLine`, `fcn_general_calculation_point_to_line_distances_squared` (text), `script_test_fcn_BoundedAStar_calculatePointToLineDistSquared`

**`fcn_BoundedAStar_countObstaclesInPath`**
- calls: `fcn_DebugTools_checkInputsToFunctions`
- called by: `fcn_general_calculation_count_obs_in_path` (text), `script_planning_performed_at_multiple_costs`, `script_test_fcn_BoundedAStar_countObstaclesInPath`

**`fcn_BoundedAStar_polytopeCalculateDualPerimeters`**
- calls: `fcn_BoundedAStar_polytopePointGapLocation`, `fcn_MapGen_plotPolytopes`
- called by: `fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath`, `fcn_polytope_calculation_dual_perimeters` (text), `script_test_fcn_BoundedAStar_polytopeCalculateDualPerimeters`

**`fcn_BoundedAStar_polytopePointGapLocation`**
- calls: `fcn_DebugTools_checkInputsToFunctions`, `fcn_VGraph_calculatePointsOnLines`
- called by: `fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes`, `fcn_BoundedAStar_polytopeCalculateDualPerimeters`, `fcn_polytope_calculation_point_gap_location` (text), `script_test_fcn_BoundedAStar_polytopePointGapLocation`

**`fcn_BoundedAStar_polytopesNearLine`**
- calls: `fcn_BoundedAStar_calculatePointToLineDistSquared`, `fcn_DebugTools_checkInputsToFunctions`, `fcn_MapGen_plotPolytopes`
- called by: `fcn_BoundedAStar_AStarBounded`, `fcn_BoundedAStar_straightPlanner`, `fcn_polytope_calculation_polytopes_near_the_line` (text), `script_test_fcn_BoundedAStar_polytopesNearLine`

**`fcn_BoundedAStar_straightPlanner`**
- calls: `fcn_BoundedAStar_polytopesNearLine`, `fcn_DebugTools_checkInputsToFunctions`, `fcn_MapGen_plotPolytopes`, `fcn_geometry_findIntersectionOfSegments`
- called by: `fcn_BoundedAStar_AStarBounded`, `fcn_algorithm_straight_planner` (text), `script_test_fcn_BoundedAStar_straightPlanner`

**`fcn_Visibility_linePolytopeIntersections`**
- calls: `fcn_DebugTools_checkInputsToFunctions`, `fcn_MapGen_plotPolytopes`
- called by: `fcn_BoundedAStar_AStarBounded`, `fcn_visibility_line_polytope_intersections` (text), `script_Path_Planning_testing`, `script_test_fcn_BoundedAStar_calculateBoundingEllipseMinPerimPa`, `script_test_fcn_Visibility_linePolytopeIntersections`

## Functions/ToVisibility3D

**`fcn_BoundedAStar_animateTimespacePathPlan`**
- calls: `gif`
- called by: `script_test_3d_polytope`, `script_test_fcn_BoundedAStar_animateTimespacePathPlan`

**`fcn_BoundedAStar_checkReachability`**
- calls: nothing
- called by: `fcn_MedialAxis_generateAltRoutesFromNode`, `fcn_MedialAxis_plannerWrapper`, `fcn_MedialAxis_replanWrapper`, `fcn_check_reachability` (text), `script_animate_dilation_replan`, `script_demo_fcn_BoundedAStar_Astar3d`, `script_test_3d_polytope`, `script_test_3d_polytope_multiple`, `script_test_3d_polytope_multiple_goal_sorting_heuristic`, `script_test_3d_polytope_multiple_threadpulling`, `script_test_3d_rectangle`, `script_test_alternate_path_generation`, `script_test_fcn_BoundedAStar_checkReachability`, `script_test_fcn_BoundedAStar_createPhantomGoal`, `script_test_polytope_canyon`, `script_test_polytope_canyon_corridor_width_incentive_weighting`, `script_test_polytope_canyon_replan`, `script_test_polytope_canyon_replan_with_dilation`, `script_test_potential_field_hybrid`, `script_test_vgraph_compression`, `script_test_voronoi_planning`, `script_test_voronoi_planning_alt_paths`, `script_test_voronoi_planning_alt_paths_from_node`, `script_test_voronoi_planning_alt_paths_local`, `script_test_voronoi_planning_hill`

**`fcn_BoundedAStar_interpolatePolytopesInTime`**
- calls: `fcn_BoundedAStar_makeTriangularSurfelsFromFacets`
- called by: `fcn_Visibility_3dGraphGlobal`, `fcn_interpolate_polytopes_in_time` (text), `script_test_3d_polytope`, `script_test_3d_polytope_multiple`, `script_test_fcn_BoundedAStar_Astar3d`, `script_test_fcn_BoundedAStar_animateTimespacePathPlan`, `script_test_fcn_BoundedAStar_checkReachability`, `script_test_fcn_BoundedAStar_createPhantomGoal`, `script_test_fcn_BoundedAStar_interpolatePolytopesInTime`, `script_test_fcn_Visibility_3dGraphAddPoints`, `script_test_fcn_Visibility_3dGraphGlobal`

**`fcn_BoundedAStar_interpolateRouteInTime`**
- calls: nothing
- called by: `fcn_interpolate_route_in_time` (text), `script_test_3d_polytope`, `script_test_fcn_BoundedAStar_Astar3d`, `script_test_fcn_BoundedAStar_checkReachability`, `script_test_fcn_BoundedAStar_createPhantomGoal`, `script_test_fcn_BoundedAStar_interpolateRouteInTime`

**`fcn_BoundedAStar_interpolateRouteSpatially`**
- calls: `fcn_DebugTools_checkInputsToFunctions`
- called by: `fcn_interpolate_route_spatially` (text), `script_test_fcn_BoundedAStar_interpolateRouteSpatially`

**`fcn_BoundedAStar_makeFacetsFromVerts`**
- calls: `fcn_BoundedAStar_makeTriangularSurfelsFromFacets`
- called by: `fcn_make_facets_from_verts` (text), `script_test_3d_polytope`, `script_test_3d_polytope_multiple`, `script_test_fcn_BoundedAStar_Astar3d`, `script_test_fcn_BoundedAStar_animateTimespacePathPlan`, `script_test_fcn_BoundedAStar_checkReachability`, `script_test_fcn_BoundedAStar_interpolatePolytopesInTime`, `script_test_fcn_BoundedAStar_interpolateRouteInTime`, `script_test_fcn_BoundedAStar_makeFacetsFromVerts`, `script_test_fcn_BoundedAStar_makeTriangularSurfelsFromFacets`, `script_test_fcn_Visibility_3dGraphAddPoints`, `script_test_fcn_Visibility_3dGraphGlobal`

**`fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons`**
- calls: `fcn_MapGen_plotPolytopes`
- called by: `fcn_make_timespace_polyhedra_from_polygons` (text), `script_test_3d_polytope_multiple`, `script_test_fcn_BoundedAStar_Astar3d`, `script_test_fcn_BoundedAStar_animateTimespacePathPlan`, `script_test_fcn_BoundedAStar_checkReachability`, `script_test_fcn_BoundedAStar_interpolatePolytopesInTime`, `script_test_fcn_BoundedAStar_interpolateRouteInTime`, `script_test_fcn_BoundedAStar_makeFacetsFromVerts`, `script_test_fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons`, `script_test_fcn_BoundedAStar_makeTriangularSurfelsFromFacets`, `script_test_fcn_Visibility_3dGraphAddPoints`, `script_test_fcn_Visibility_3dGraphGlobal`

**`fcn_BoundedAStar_makeTriangularSurfelsFromFacets`**
- calls: nothing
- called by: `fcn_BoundedAStar_interpolatePolytopesInTime`, `fcn_BoundedAStar_makeFacetsFromVerts`, `fcn_make_triangular_surfels_from_facets` (text), `script_test_3d_polytope`, `script_test_3d_polytope_multiple`, `script_test_fcn_BoundedAStar_Astar3d`, `script_test_fcn_BoundedAStar_animateTimespacePathPlan`, `script_test_fcn_BoundedAStar_checkReachability`, `script_test_fcn_BoundedAStar_interpolatePolytopesInTime`, `script_test_fcn_BoundedAStar_interpolateRouteInTime`, `script_test_fcn_BoundedAStar_makeTriangularSurfelsFromFacets`, `script_test_fcn_Visibility_3dGraphAddPoints`, `script_test_fcn_Visibility_3dGraphGlobal`

**`fcn_Visibility_3dGraphAddPoints`**
- calls: `TriangleRayIntersection`, `fcn_DebugTools_checkInputsToFunctions`, `fcn_Visibility_3dGraphGlobal`
- called by: `fcn_visibility_graph_3d_add_points` (text), `script_test_fcn_Visibility_3dGraphAddPoints`

**`fcn_Visibility_3dGraphGlobal`**
- calls: `TriangleRayIntersection`, `fcn_BoundedAStar_interpolatePolytopesInTime`, `fcn_DebugTools_checkInputsToFunctions`
- called by: `fcn_Visibility_3dGraphAddPoints`, `fcn_visibility_graph_3d_global` (text), `script_test_3d_polytope`, `script_test_3d_polytope_multiple`, `script_test_fcn_BoundedAStar_animateTimespacePathPlan`, `script_test_fcn_BoundedAStar_checkReachability`, `script_test_fcn_BoundedAStar_createPhantomGoal`, `script_test_fcn_Visibility_3dGraphAddPoints`, `script_test_fcn_Visibility_3dGraphGlobal`

**`fcn_animate_timespace_path_plan`**
- calls: `gif`
- called by: `script_demo_fcn_BoundedAStar_Astar3d`, `script_test_3d`, `script_test_3d_polytope_multiple`, `script_test_3d_polytope_multiple_goal_sorting_heuristic`, `script_test_3d_polytope_multiple_threadpulling`, `script_test_3d_rectangle`, `script_test_potential_field_hybrid`, `script_test_potential_field_hybrid_small`
