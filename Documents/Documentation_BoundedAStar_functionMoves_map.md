# Function map of BoundedAStar (generated, do not edit by hand)

Made from the code by `claudeRun_w004DependencyMap.m`; how it works is in `Documentation_BoundedAStar_functionMoves.md`, section 2. Run it again after a move and compare with git.

Files read: 195. Caller-callee pairs: 707. "(text)" marks a name found only inside quotes, such as a warning. "missing" means neither this repo nor the seven installed libraries has it.

## Functions

**`fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath`**
- calls: `fcn_BoundedAStar_calculateDualPerimeters`, `fcn_DebugTools_checkInputsToFunctions`
- called by: `fcn_BoundedAStar_planPath`, `fcn_bounding_ellipse_min_perimeter_path` (text), `script_study_Path_Planning_testing`, `script_test_fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath`

**`fcn_BoundedAStar_calculateBoundingEllipsePolytope`**
- calls: `fcn_DebugTools_checkInputsToFunctions`, `fcn_MapGen_plotPolytopes`
- called by: `fcn_BoundedAStar_planPath`, `fcn_bounding_ellipse_polytope_bounding_box` (text), `script_study_Path_Planning_testing`, `script_test_fcn_BoundedAStar_calculateBoundingEllipsePolytope`

**`fcn_BoundedAStar_calculateDualPerimeters`**
- calls: `fcn_BoundedAStar_findGapOfPoint`, `fcn_MapGen_plotPolytopes`
- called by: `fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath`, `fcn_BoundedAStar_polytopeCalculateDualPerimeters`, `script_test_fcn_BoundedAStar_calculateDualPerimeters`

**`fcn_BoundedAStar_findGapOfPoint`**
- calls: `fcn_DebugTools_checkInputsToFunctions`, `fcn_VGraph_calculatePointsOnLines`
- called by: `fcn_BoundedAStar_calculateDualPerimeters`, `fcn_BoundedAStar_planPathThroughPolytopes`, `fcn_BoundedAStar_polytopePointGapLocation`, `script_test_fcn_BoundedAStar_findGapOfPoint`

**`fcn_BoundedAStar_planPath`**
- calls: `fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath`, `fcn_BoundedAStar_calculateBoundingEllipsePolytope`, `fcn_BoundedAStar_polytopesNearLine`, `fcn_BoundedAStar_straightPlanner`, `fcn_MapGen_plotPolytopes`, `fcn_VGraph_clearAndBlockedPoints`, `fcn_VGraph_selfBlockedPoints`, `fcn_Visibility_linePolytopeIntersections`
- called by: `fcn_BoundedAStar_AStarBounded`, `fcn_BoundedAStar_planPathThroughPolytopes`, `script_study_basic_map_gen_and_path_planning_starting_in_obstacle`, `script_test_fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath`, `script_test_fcn_BoundedAStar_planPath`

**`fcn_BoundedAStar_planPathThroughPolytopes`**
- calls: `fcn_BoundedAStar_findGapOfPoint`, `fcn_BoundedAStar_planPath`, `fcn_MapGen_plotPolytopes`, `fcn_VGraph_polytopePointsInPolytopes`, `fcn_VGraph_polytopesGenerateAllPtsTable`
- called by: `fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes`, `script_study_Path_Planning_testing`, `script_study_basic_map_gen_and_path_planning`, `script_study_concave_visibility_and_planning`, `script_study_generate_through_at_vertices_data`, `script_study_linear_occupancy`, `script_study_planning_performed_at_multiple_costs`, `script_study_planning_performed_on_drawn_map`, `script_study_repeated_basic_map_gen_and_path_planning`, `script_test_fcn_BoundedAStar_planPathThroughPolytopes`

## Functions/DEPRECATED

**`fcn_BoundedAStar_AStarBounded`**
- calls: `fcn_BoundedAStar_planPath`
- called by: `fcn_algorithm_bound_Astar` (text), `script_test_fcn_BoundedAStar_planPath`

**`fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes`**
- calls: `fcn_BoundedAStar_planPathThroughPolytopes`
- called by: `fcn_algorithm_setup_bound_Astar_for_tiled_polytopes` (text), `script_test_fcn_BoundedAStar_planPathThroughPolytopes`

**`fcn_BoundedAStar_polytopeCalculateDualPerimeters`**
- calls: `fcn_BoundedAStar_calculateDualPerimeters`
- called by: `fcn_polytope_calculation_dual_perimeters` (text), `script_test_fcn_BoundedAStar_calculateDualPerimeters`

**`fcn_BoundedAStar_polytopePointGapLocation`**
- calls: `fcn_BoundedAStar_findGapOfPoint`
- called by: `fcn_polytope_calculation_point_gap_location` (text), `script_test_fcn_BoundedAStar_findGapOfPoint`

**`fcn_algorithm_Astar`**
- calls: nothing
- called by: `app_gui_cost_function_tuning_front_end.mlapp`, `script_test_fcn_algorithm_Astar`

**`fcn_algorithm_generate_cost_graph`**
- calls: nothing
- called by: `app_gui_cost_function_tuning_front_end.mlapp`, `script_test_3d`, `script_test_fcn_algorithm_Astar`

**`fcn_algorithm_generate_dilation_robustness_matrix`**
- calls: nothing
- called by: `app_gui_cost_function_tuning_front_end.mlapp`, `script_fcn_algorithm_generate_dilation_robustness_matrix`

**`fcn_check_reachability`**
- calls: nothing
- called by: `app_gui_cost_function_tuning_front_end.mlapp`, `script_test_3d`

**`fcn_visibility_clear_and_blocked_points`**
- calls: nothing
- called by: `fcn_algorithm_bound_Astar`, `fcn_visibility_clear_and_blocked_points_global`, `fcn_visibility_graph_add_obstacle`, `fcn_visibility_graph_remove_obstacle`

**`fcn_visibility_clear_and_blocked_points_global`**
- calls: `fcn_visibility_clear_and_blocked_points`
- called by: `app_gui_cost_function_tuning_front_end.mlapp`, `fcn_find_edge_weights`, `script_test_fcn_algorithm_Astar`, `script_test_fcn_algorithm_greedy_planner`

## Functions/ToAStar

**`fcn_BoundedAStar_Astar`**
- calls: `fcn_AStar_planPath`, `fcn_DebugTools_checkInputsToFunctions`, `fcn_MapGen_plotPolytopes`
- called by: `fcn_MedialAxis_generateAltRoutesFromNode`, `fcn_MedialAxis_plannerWrapper`, `fcn_MedialAxis_replanWrapper`, `fcn_algorithm_Astar` (text), `script_demo_fcn_BoundedAStar_Astar`, `script_study_alternate_path_generation`, `script_study_animate_dilation_replan`, `script_study_polytope_canyon`, `script_study_polytope_canyon_corridor_width_incentive_weighting`, `script_study_polytope_canyon_replan`, `script_study_polytope_canyon_replan_with_dilation`, `script_study_vgraph_compression`, `script_study_voronoi_planning`, `script_study_voronoi_planning_alt_paths`, `script_study_voronoi_planning_alt_paths_from_node`, `script_study_voronoi_planning_alt_paths_local`, `script_study_voronoi_planning_hill`, `script_test_fcn_BoundedAStar_Astar`

**`fcn_BoundedAStar_Astar3d`**
- calls: `fcn_AStar_planPath`, `fcn_DebugTools_checkInputsToFunctions`
- called by: `fcn_algorithm_Astar3d` (text), `script_demo_fcn_BoundedAStar_Astar3d`, `script_study_3d_polytope`, `script_study_3d_polytope_multiple`, `script_study_3d_polytope_multiple_goal_sorting_heuristic`, `script_study_3d_polytope_multiple_threadpulling`, `script_study_3d_rectangle`, `script_study_potential_field_hybrid`, `script_study_potential_field_hybrid_small`, `script_test_fcn_BoundedAStar_Astar3d`, `script_test_fcn_BoundedAStar_animateTimespacePathPlan`

**`fcn_BoundedAStar_createPhantomGoal`**
- calls: `fcn_DebugTools_checkInputsToFunctions`
- called by: `fcn_algorithm_create_phantom_goal` (text), `script_study_3d_polytope_multiple`, `script_test_fcn_BoundedAStar_Astar3d`, `script_test_fcn_BoundedAStar_createPhantomGoal`

**`fcn_BoundedAStar_generateCostGraph`**
- calls: `fcn_AStar_generateCostGraph`
- called by: `script_demo_fcn_BoundedAStar_Astar`, `script_demo_fcn_BoundedAStar_Astar3d`, `script_study_3d_polytope`, `script_study_3d_polytope_multiple`, `script_study_3d_polytope_multiple_goal_sorting_heuristic`, `script_study_3d_polytope_multiple_threadpulling`, `script_study_3d_rectangle`, `script_study_alternate_path_generation`, `script_study_animate_dilation_replan`, `script_study_polytope_canyon`, `script_study_polytope_canyon_corridor_width_incentive_weighting`, `script_study_polytope_canyon_replan`, `script_study_polytope_canyon_replan_with_dilation`, `script_study_potential_field_hybrid`, `script_study_potential_field_hybrid_small`, `script_study_vgraph_compression`, `script_test_fcn_BoundedAStar_Astar`, `script_test_fcn_BoundedAStar_Astar3d`, `script_test_fcn_BoundedAStar_animateTimespacePathPlan`, `script_test_fcn_BoundedAStar_createPhantomGoal`, `script_test_fcn_BoundedAStar_generateCostGraph`

**`fcn_BoundedAStar_makePotentialFieldWeightMatrix`**
- calls: nothing
- called by: `fcn_make_potential_field_weight_matrix` (text), `script_test_fcn_BoundedAStar_makePotentialFieldWeightMatrix`

## Functions/ToMedialPlanner

**`fcn_MedialAxis_addCostsToTriangleChains`**
- calls: nothing
- called by: `fcn_MedialAxis_plannerWrapper`, `script_study_voronoi_compare_vgraph_corridor_width`, `script_study_voronoi_planning`, `script_study_voronoi_planning_alt_paths`, `script_study_voronoi_planning_alt_paths_from_node`, `script_study_voronoi_planning_alt_paths_local`, `script_test_fcn_MedialAxis_addCostsToTriangleChains`, `script_test_fcn_MedialAxis_generateAltRoutesFromNode`

**`fcn_MedialAxis_addPointToAdjacencyMatrixAndTriangleChains`**
- calls: nothing
- called by: `fcn_MedialAxis_plannerWrapper`, `fcn_MedialAxis_replanWrapper`, `script_study_voronoi_planning`, `script_study_voronoi_planning_alt_paths`, `script_study_voronoi_planning_alt_paths_from_node`, `script_study_voronoi_planning_alt_paths_local`, `script_test_fcn_MedialAxis_addPointToAdjacencyMatrixAndTriangleChains`, `script_test_fcn_MedialAxis_generateAltRoutesFromNode`

**`fcn_MedialAxis_generateAltRoutesFromNode`**
- calls: `fcn_BoundedAStar_Astar`, `fcn_BoundedAStar_checkReachability`, `fcn_MedialAxis_makeCostGraphAndAllPoints`, `fcn_MedialAxis_processRoute`
- called by: `script_study_voronoi_planning_alt_paths_from_node`, `script_test_fcn_MedialAxis_generateAltRoutesFromNode`

**`fcn_MedialAxis_makeAdjacencyMatrixAndTriangleChains`**
- calls: `fcn_MapGen_polytopesIncreaseVertexCount`
- called by: `fcn_MedialAxis_plannerWrapper`, `script_study_voronoi_compare_vgraph_corridor_width`, `script_study_voronoi_planning`, `script_study_voronoi_planning_alt_paths`, `script_study_voronoi_planning_alt_paths_from_node`, `script_study_voronoi_planning_alt_paths_local`, `script_test_fcn_MedialAxis_generateAltRoutesFromNode`, `script_test_fcn_MedialAxis_makeAdjacencyMatrixAndTriangleChains`

**`fcn_MedialAxis_makeCostGraphAndAllPoints`**
- calls: nothing
- called by: `fcn_MedialAxis_generateAltRoutesFromNode`, `fcn_MedialAxis_plannerWrapper`, `fcn_MedialAxis_replanWrapper`, `script_study_voronoi_planning`, `script_study_voronoi_planning_alt_paths`, `script_study_voronoi_planning_alt_paths_from_node`, `script_study_voronoi_planning_alt_paths_local`, `script_test_fcn_MedialAxis_makeCostGraphAndAllPoints`

**`fcn_MedialAxis_plannerWrapper`**
- calls: `fcn_BoundedAStar_Astar`, `fcn_BoundedAStar_checkReachability`, `fcn_MapGen_polytopesFillFieldsFromVertices`, `fcn_MedialAxis_addCostsToTriangleChains`, `fcn_MedialAxis_addPointToAdjacencyMatrixAndTriangleChains`, `fcn_MedialAxis_makeAdjacencyMatrixAndTriangleChains`, `fcn_MedialAxis_makeCostGraphAndAllPoints`, `fcn_MedialAxis_processRoute`, `fcn_MedialAxis_pruneGraph`
- called by: `fcn_MedialAxis_replanWrapper` (text), `script_study_voronoi_planning_interface`, `script_test_fcn_MedialAxis_plannerWrapper`, `script_test_fcn_MedialAxis_replanWrapper`

**`fcn_MedialAxis_processRoute`**
- calls: nothing
- called by: `fcn_MedialAxis_generateAltRoutesFromNode`, `fcn_MedialAxis_plannerWrapper`, `fcn_MedialAxis_replanWrapper`, `script_study_voronoi_planning`, `script_study_voronoi_planning_alt_paths`, `script_study_voronoi_planning_alt_paths_from_node`, `script_study_voronoi_planning_alt_paths_local`, `script_test_fcn_MedialAxis_processRoute`

**`fcn_MedialAxis_pruneGraph`**
- calls: `fcn_MedialAxis_removeDeadEnds`, `fcn_MedialAxis_removeThroughNodes`
- called by: `fcn_MedialAxis_plannerWrapper`, `script_study_voronoi_compare_vgraph_corridor_width`, `script_study_voronoi_planning`, `script_study_voronoi_planning_alt_paths`, `script_study_voronoi_planning_alt_paths_from_node`, `script_study_voronoi_planning_alt_paths_local`, `script_test_fcn_MedialAxis_generateAltRoutesFromNode`, `script_test_fcn_MedialAxis_pruneGraph`

**`fcn_MedialAxis_removeDeadEnds`**
- calls: nothing
- called by: `fcn_MedialAxis_pruneGraph`, `script_test_fcn_MedialAxis_removeDeadEnds`

**`fcn_MedialAxis_removeThroughNodes`**
- calls: nothing
- called by: `fcn_MedialAxis_pruneGraph`, `script_test_fcn_MedialAxis_removeThroughNodes`

**`fcn_MedialAxis_replanWrapper`**
- calls: `fcn_BoundedAStar_Astar`, `fcn_BoundedAStar_checkReachability`, `fcn_MedialAxis_addPointToAdjacencyMatrixAndTriangleChains`, `fcn_MedialAxis_makeCostGraphAndAllPoints`, `fcn_MedialAxis_processRoute`
- called by: `script_study_voronoi_planning_interface`, `script_test_fcn_MedialAxis_replanWrapper`

## Functions/ToPlannerHelpers

**`fcn_BoundedAStar_calculatePointToLineDistSquared`**
- calls: nothing
- called by: `fcn_BoundedAStar_polytopesNearLine`, `fcn_general_calculation_point_to_line_distances_squared` (text), `script_test_fcn_BoundedAStar_calculatePointToLineDistSquared`

**`fcn_BoundedAStar_checkReachability`**
- calls: nothing
- called by: `fcn_MedialAxis_generateAltRoutesFromNode`, `fcn_MedialAxis_plannerWrapper`, `fcn_MedialAxis_replanWrapper`, `fcn_check_reachability` (text), `script_demo_fcn_BoundedAStar_Astar3d`, `script_study_3d_polytope`, `script_study_3d_polytope_multiple`, `script_study_3d_polytope_multiple_goal_sorting_heuristic`, `script_study_3d_polytope_multiple_threadpulling`, `script_study_3d_rectangle`, `script_study_alternate_path_generation`, `script_study_animate_dilation_replan`, `script_study_polytope_canyon`, `script_study_polytope_canyon_corridor_width_incentive_weighting`, `script_study_polytope_canyon_replan`, `script_study_polytope_canyon_replan_with_dilation`, `script_study_potential_field_hybrid`, `script_study_vgraph_compression`, `script_study_voronoi_planning`, `script_study_voronoi_planning_alt_paths`, `script_study_voronoi_planning_alt_paths_from_node`, `script_study_voronoi_planning_alt_paths_local`, `script_study_voronoi_planning_hill`, `script_test_fcn_BoundedAStar_checkReachability`, `script_test_fcn_BoundedAStar_createPhantomGoal`

**`fcn_BoundedAStar_countObstaclesInPath`**
- calls: `fcn_DebugTools_checkInputsToFunctions`
- called by: `fcn_general_calculation_count_obs_in_path` (text), `script_study_generate_through_at_vertices_data`, `script_study_planning_performed_at_multiple_costs`, `script_test_fcn_BoundedAStar_countObstaclesInPath`

**`fcn_BoundedAStar_polytopesNearLine`**
- calls: `fcn_BoundedAStar_calculatePointToLineDistSquared`, `fcn_DebugTools_checkInputsToFunctions`, `fcn_MapGen_plotPolytopes`
- called by: `fcn_BoundedAStar_planPath`, `fcn_BoundedAStar_straightPlanner`, `fcn_polytope_calculation_polytopes_near_the_line` (text), `script_test_fcn_BoundedAStar_polytopesNearLine`

**`fcn_Visibility_linePolytopeIntersections`**
- calls: `fcn_DebugTools_checkInputsToFunctions`, `fcn_MapGen_plotPolytopes`
- called by: `fcn_BoundedAStar_planPath`, `fcn_visibility_line_polytope_intersections` (text), `script_study_Path_Planning_testing`, `script_test_fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath`, `script_test_fcn_Visibility_linePolytopeIntersections`

## Functions/ToStraightPlanner

**`fcn_BoundedAStar_straightPlanner`**
- calls: `fcn_BoundedAStar_polytopesNearLine`, `fcn_MapGen_plotPolytopes`, `fcn_Path_findSensorHitOnWall`
- called by: `fcn_BoundedAStar_planPath`, `fcn_algorithm_straight_planner` (text), `script_test_fcn_BoundedAStar_straightPlanner`

## Functions/ToVisibility3D

**`fcn_BoundedAStar_animateTimespacePathPlan`**
- calls: `gif`
- called by: `script_demo_fcn_BoundedAStar_Astar3d`, `script_study_3d_polytope`, `script_study_3d_polytope_multiple`, `script_study_3d_polytope_multiple_goal_sorting_heuristic`, `script_study_3d_polytope_multiple_threadpulling`, `script_study_3d_rectangle`, `script_study_potential_field_hybrid`, `script_study_potential_field_hybrid_small`, `script_test_fcn_BoundedAStar_animateTimespacePathPlan`

**`fcn_BoundedAStar_interpolatePolytopesInTime`**
- calls: `fcn_BoundedAStar_makeTriangularSurfelsFromFacets`
- called by: `fcn_interpolate_polytopes_in_time` (text), `script_demo_fcn_BoundedAStar_Astar3d`, `script_study_3d_polytope`, `script_study_3d_polytope_multiple`, `script_study_3d_polytope_multiple_goal_sorting_heuristic`, `script_study_3d_polytope_multiple_threadpulling`, `script_study_3d_rectangle`, `script_study_potential_field_hybrid`, `script_study_potential_field_hybrid_small`, `script_test_fcn_BoundedAStar_Astar3d`, `script_test_fcn_BoundedAStar_animateTimespacePathPlan`, `script_test_fcn_BoundedAStar_checkReachability`, `script_test_fcn_BoundedAStar_createPhantomGoal`, `script_test_fcn_BoundedAStar_interpolatePolytopesInTime`, `script_test_fcn_Visibility_3dGraphAddPoints`, `script_test_fcn_Visibility_3dGraphGlobal`

**`fcn_BoundedAStar_interpolateRouteInTime`**
- calls: nothing
- called by: `fcn_interpolate_route_in_time` (text), `script_demo_fcn_BoundedAStar_Astar3d`, `script_study_3d_polytope`, `script_study_3d_polytope_multiple`, `script_study_3d_polytope_multiple_goal_sorting_heuristic`, `script_study_3d_polytope_multiple_threadpulling`, `script_study_3d_rectangle`, `script_study_potential_field_hybrid`, `script_study_potential_field_hybrid_small`, `script_test_fcn_BoundedAStar_Astar3d`, `script_test_fcn_BoundedAStar_animateTimespacePathPlan`, `script_test_fcn_BoundedAStar_checkReachability`, `script_test_fcn_BoundedAStar_createPhantomGoal`, `script_test_fcn_BoundedAStar_interpolatePolytopesInTime`, `script_test_fcn_BoundedAStar_interpolateRouteInTime`

**`fcn_BoundedAStar_interpolateRouteSpatially`**
- calls: `fcn_DebugTools_checkInputsToFunctions`
- called by: `fcn_interpolate_route_spatially` (text), `script_study_animate_dilation_replan`, `script_test_fcn_BoundedAStar_interpolateRouteSpatially`

**`fcn_BoundedAStar_makeFacetsFromVerts`**
- calls: `fcn_BoundedAStar_makeTriangularSurfelsFromFacets`
- called by: `fcn_make_facets_from_verts` (text), `script_study_3d_polytope`, `script_study_3d_polytope_multiple`, `script_study_3d_polytope_multiple_goal_sorting_heuristic`, `script_study_3d_rectangle`, `script_study_potential_field_hybrid`, `script_study_potential_field_hybrid_small`, `script_test_fcn_BoundedAStar_Astar3d`, `script_test_fcn_BoundedAStar_animateTimespacePathPlan`, `script_test_fcn_BoundedAStar_checkReachability`, `script_test_fcn_BoundedAStar_createPhantomGoal`, `script_test_fcn_BoundedAStar_interpolatePolytopesInTime`, `script_test_fcn_BoundedAStar_interpolateRouteInTime`, `script_test_fcn_BoundedAStar_makeFacetsFromVerts`, `script_test_fcn_BoundedAStar_makeTriangularSurfelsFromFacets`, `script_test_fcn_Visibility_3dGraphAddPoints`, `script_test_fcn_Visibility_3dGraphGlobal`

**`fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons`**
- calls: `fcn_MapGen_plotPolytopes`
- called by: `fcn_make_timespace_polyhedra_from_polygons` (text), `script_study_3d_polytope_multiple`, `script_study_3d_polytope_multiple_goal_sorting_heuristic`, `script_study_potential_field_hybrid`, `script_test_fcn_BoundedAStar_Astar3d`, `script_test_fcn_BoundedAStar_checkReachability`, `script_test_fcn_BoundedAStar_createPhantomGoal`, `script_test_fcn_BoundedAStar_interpolatePolytopesInTime`, `script_test_fcn_BoundedAStar_interpolateRouteInTime`, `script_test_fcn_BoundedAStar_makeFacetsFromVerts`, `script_test_fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons`, `script_test_fcn_BoundedAStar_makeTriangularSurfelsFromFacets`, `script_test_fcn_Visibility_3dGraphAddPoints`, `script_test_fcn_Visibility_3dGraphGlobal`

**`fcn_BoundedAStar_makeTriangularSurfelsFromFacets`**
- calls: nothing
- called by: `fcn_BoundedAStar_interpolatePolytopesInTime`, `fcn_BoundedAStar_makeFacetsFromVerts`, `fcn_make_triangular_surfels_from_facets` (text), `script_study_3d_polytope`, `script_study_3d_polytope_multiple`, `script_study_3d_polytope_multiple_goal_sorting_heuristic`, `script_study_3d_polytope_multiple_threadpulling`, `script_study_3d_rectangle`, `script_study_potential_field_hybrid`, `script_study_potential_field_hybrid_small`, `script_test_fcn_BoundedAStar_Astar3d`, `script_test_fcn_BoundedAStar_animateTimespacePathPlan`, `script_test_fcn_BoundedAStar_checkReachability`, `script_test_fcn_BoundedAStar_createPhantomGoal`, `script_test_fcn_BoundedAStar_interpolatePolytopesInTime`, `script_test_fcn_BoundedAStar_interpolateRouteInTime`, `script_test_fcn_BoundedAStar_makeTriangularSurfelsFromFacets`, `script_test_fcn_Visibility_3dGraphAddPoints`, `script_test_fcn_Visibility_3dGraphGlobal`

**`fcn_Visibility_3dEdgesThroughObstacles`**
- calls: `TriangleRayIntersection`
- called by: `fcn_Visibility_3dGraphAddPoints`, `fcn_Visibility_3dGraphGlobal`, `script_test_fcn_Visibility_3dEdgesThroughObstacles`

**`fcn_Visibility_3dGraphAddPoints`**
- calls: `TriangleRayIntersection`, `fcn_DebugTools_checkInputsToFunctions`, `fcn_Visibility_3dEdgesThroughObstacles`, `fcn_Visibility_3dGraphGlobal`
- called by: `fcn_visibility_graph_3d_add_points` (text), `script_test_fcn_Visibility_3dGraphAddPoints`

**`fcn_Visibility_3dGraphGlobal`**
- calls: `TriangleRayIntersection`, `fcn_DebugTools_checkInputsToFunctions`, `fcn_Visibility_3dEdgesThroughObstacles`
- called by: `fcn_Visibility_3dGraphAddPoints`, `fcn_visibility_graph_3d_global` (text), `script_demo_fcn_BoundedAStar_Astar3d`, `script_study_3d_polytope`, `script_study_3d_polytope_multiple`, `script_study_3d_polytope_multiple_goal_sorting_heuristic`, `script_study_3d_polytope_multiple_threadpulling`, `script_study_3d_rectangle`, `script_study_potential_field_hybrid`, `script_study_potential_field_hybrid_small`, `script_test_fcn_BoundedAStar_Astar3d`, `script_test_fcn_BoundedAStar_animateTimespacePathPlan`, `script_test_fcn_BoundedAStar_checkReachability`, `script_test_fcn_BoundedAStar_createPhantomGoal`, `script_test_fcn_Visibility_3dGraphAddPoints`, `script_test_fcn_Visibility_3dGraphGlobal`
