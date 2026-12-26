%% Introduction to and Purpose of the Code
% This is the explanation of the code that can be found by running
%       script_demo_BoundedAStar.m
% This is a script to demonstrate the functions within the BoundedAStar code
% library. This code repo is typically located at:
%   https://github.com/ivsg-psu/PathPlanning_GridFreePathPlanners_BoundedAStar
%
% If you have questions or comments, please contact Sean Brennan at
% sbrennan@psu.edu
%
% IVSG template: main demo v1.9 (2026-12-23)
% IVSG template release: v1.10 (2026-12-24)
%
% The purpose of the code is to plan paths through fields of polygon
% obstacles without a grid: the route goes from corner to corner. The
% bounded A* planner searches only inside an ellipse around start and finish.
%
% The first run downloads the libraries listed in dependencies.json from
% GitHub into the Utilities folder.

% REVISION HISTORY:
% 2025_07_03 - Sean Brennan / Kaelea Hayes
% - First write of the function, using the "MapGen" library as starter
%
% 2025_07_07 - Sean Brennan and Kaelea Hayes
% - Starting integration of MapGen into codes
% - Updated MapGen library to support integration
%
% 2025_07_26 - Sean Brennan
% - Updated DebugTools to DebugTools_v2025_07_15
%
% 2025_07_28 - Sean Brennan
% - Updated MapGen to MapGenClass_v2025_07_28b
% - Added Path library, PathClass_v2025_07_06
% - DEPRECATED fcn_polytope_generation_halton_voronoi_tiling
%    % * now: fcn_MapGen_generatePolysFromSeedGeneratorNames('haltonset',
%    %   % [low_pt high_pt])
% - DEPRECATED fcn_polytope_editing_remove_edge_polytopes
%    % * now: fcn_MapGen_polytopesDeleteByAABB
% - DEPRECATED fcn_polytope_editing_shrink_to_average_max_radius_with_variance
%    % * now: fcn_MapGen_polytopesShrinkToRadius
% - DEPRECATED fcn_polytope_editing_set_all_costs
%    % * now: fcn_MapGen_polytopesSetCosts
% - Updated script_demo_fcn_BoundedAStar_Astar with MapGen functions
% - Working through all other scripts
% - DEPRECATED fcn_general_calculation_euclidean_point_to_point_distance
%   % * now hard-coded as sum((diff).^2,2).^0.5;
% - DEPRECATED fcn_Map_Generation_map_name_to_map
%   % * now fcn_MapGen_generatePolysFromName
% - DEPRECATED fcn_polytope_calculation_centroid_and_area
%   % * now fcn_MapGen_polytopeCentroidAndArea
% - Removed folder: Example_Map_Generation_Code
%
% 2025_07_28 - K. Hayes
% - DEPRECATED: fcn_algorithm_Astar
%    % * now: fcn_BoundedAStar_Astar
% - DEPRECATED: fcn_algorithm_Astar3d
%    % * now: fcn_BoundedAStar_Astar3d
% - DEPRECATED: fcn_algorithm_bound_Astar
%    % * now: fcn_BoundedAStar_AstarBounded
% - DEPRECATED: fcn_algorithm_setup_bound_Astar_for_tiled_polytopes
%    % * now: fcn_BoundedAStar_AstarBoundedSetupForTiledPolytopes
% - DEPRECATED: fcn_bounding_ellipse_min_perimeter_path
%    % * now: fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath
% - DEPRECATED: fcn_visibility_clear_and_blocked_points
%    % * now: fcn_Visibility_clearAndBlockedPoints
% - Added test script starters for new function versions
%
% 2025_07_29 - Sean Brennan (in progress)
% - Fixed bug with generation of polys
%   % * AABB and expansion were switched in argument ordering
% - DEPRECATED: fcn_BoundedAStar_plotPolytopes
% - DEPRECATED: fcn_plot_polytopes
%   % * now fcn_MapGen_plotPolytopes
% - DEPRECATED: fcn_BoundedAStar_polytopeEditingShrinkEvenly
%   % * now trying to get this to be fixed in script_test_fcn_Visibility_clearAndBlockedPoints
%   % * moved this function to MapGen
%   % * now called fcn_MapGen_polytopesShrinkEvenly
% - updated MapGen to MapGenClass_v2025_07_29, to address issues above
% - In fcn_BoundedAStar_AstarBounded
%   % * added plotting as part of standard debug output
%   % * pulled plotting out of test script
%   % * converted if-then (break) into if/then/else for clear code
%   %   % pass-through
% - In fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes
%   % * added plotting as part of standard debug output
%   % * pulled plotting out of test script
%   % * fixed incorrect argument list in docstrings
% (still need to finish cleanup of fcn_BoundedAStar_plotPolytopes and
% fcn_plot_polytopes function calls)
%
% 2025_07_30 - Sean Brennan (in progress)
% - Added MATLABs TSP example
% - Added missing folder to MapGen install to support GridMapGen
% - Working on fcn_BoundedAStar_reachabilityWithInputs (in progress)
%
% 2025_07_31 - K. Hayes
% - Formatting and input checking changes in remaining visibility functions
% - DEPRECATED: fcn_visibility_clear_and_blocked_points_global
%   % * now fcn_Visibility_clearAndBlockedPointsGlobal
% - DEPRECATED: fcn_BoundedAStar_AstarOLD
% - DEPRECATED: fcn_BoundedAStar_Astar3dOLD
% - DEPRECATED: fcn_visibility_graph_3d_global
%   % * now fcn_Visibility_3dGraphAddPoints
% - DEPRECATED: fcn_visibility_self_blocked_pts
%   % * now fcn_Visibility_selfBlockedPoints
% - DEPRECATED: fcn_visibility_graph_3d_add_points
%   % * now fcn_Visibility_3dGraphAddPoints
% - DEPRECATED: fcn_visibility_line_polytope_intersections
%   % * now fcn_Visibility_linePolytopeIntersections
% - DEPRECATED: fcn_visibility_graph_add_obstacle
%   % * now fcn_Visibility_addObstacle
% - DEPRECATED: fcn_visibility_graph_remove_obstacle
%   % * now fcn_Visibility_removeObstacle
% - In fcn_BoundedAStar_Astar
%   % * added debug plotting options
%   % * added polytopes to fcn inputs to allow plotting
% - In script_demo_fcn_BoundedAStar_Astar
%   % * moved plotting capabilities into function debug options
%
% 2025_07_31 - Sean Brennan (in progress)
% - Working on fcn_BoundedAStar_reachabilityWithInputs (in progress)
% - fcn_BoundedAStar_plotWindField
%   % * added h_plot output, so that the handle to plots is available
%
% 2025_08_01 - Sean Brennan
% - finished 1st version of reachabilityWithInputs.
%   % * Saved as fcn_BoundedAStar_reachabilityWithInputs
%   % * Timing speed is 10 ms per cycle, with vast majority dealing with 
%   %   % polytope expansion and merging
%   % * For expected sim length (500 steps), this is 5 seconds per sim
%   % * Assuming 10k sims, this comes out to 750 seconds per optimization,
%   %   % which is about 10 hours. Need this to be less than 1 hour if
%   %   % possible, so need 10x speed improvement minimum.
%
% 2025_08_01 - K. Hayes (in progress)
% - updating test scripts for visibility fcns for new MapGen
%   compatibility. changes made to
%   % * script_test_fcn_Visibility_clearAndBlockedPointsGlobal
%   % * script_test_fcn_Visibility_clearAndBlockedPoints
%   % * script_test_fcn_Visibility_linePolytopesIntersections
%   % * script_test_fcn_Visibility_addObstacle
% - adding debug plotting for visibility fcns. changes made to 
%   % * fcn_Visibility_clearAndBlockedPointsGlobal
%   % * fcn_Visibility_clearAndBlockedPoints
%   % * fcn_Visibility_linePolytopeIntersections
%   % * fcn_Visibility_addObstacle
%
% 2025_08_02 by S. Brennan
% Significant rewrite of fcn_BoundedAStar_reachabilityWithInputs and as
% well a "slow" form: fcn_BoundedAStar_reachabilityWithInputs_SLOW
% - Vectorized for loops for sampling speed 
% - added script_time_fcn_BoundedAStar_reachabilityWithInputs for timing 
%   tests
% - added specialized set bounds to merge search space across input points
% - modified the set methods to use edge-projection expansions for speeds
%   % * This is about 40 times faster than using set methods (!)
% - optimized code where easily changed to get fastest speeds. Single loop
%   % calls appear to take about 0.2 milliseconds with fastest settings 
% - added rule in main loop to "clean up points". Namely: the projection is
%   % only valid if the segment length created by the adjacent unit vectors
%   % has length greater than 0.5 (typically, this value is greater than
%   % .90 in real-world data)
% - updated PathClass library to PathClass_v2025_08_02
%   % * fixes bugs seen in fixing "jogs" in reachabilityWithInputs codes
% - added internal function, fcn_INTERNAL_sparsifyPoints, 
%   % * makes sure that points on bounding perimeter do not get too dense
% - Added: fcn_BoundedAStar_expandReachabilityWithWind
% - Added: script_test_fcn_BoundedAStar_expandReachabilityWithWind
%
% 2025_08_03 by S. Brennan
% - Added fcn_BoundedAStar_expandReachabilityWithWind and test script
%   % * This performs repeated calls to the expansion set, so one can 
%   %   % "see" where the feasible final set is at, trajectory, and
%   %   % difficulty
% - updated PathClass library to PathClass_v2025_08_03
%   % * gives option to set jog threshold
% 
% 2025_08_04 by s. Brennan, sbrennan@psu.edu
% - In fcn_BoundedAStar_expandReachabilityWithWind
%   % * Added cellArrayOfWindExitConditions
%   % * Added exitCondition output information
%   % * Added cellArrayOfExitInfo output information
% - in script_test_fcn_BoundedAStar_expandReachabilityWithWind
%   % * added exit condition outputs and tests
%   % * added cellArrayOfExitInfo output info and tests
%   % * added cellArrayOfWindExitConditions inputs and tests in TEST section
%
% 2025_08_05 by K. Hayes
% - updating remaining visibility fcns. see cleaning spreadsheet for
%   details
% - updating test scripts for visibility fcns for new MapGen
%   compatibility. changes made to
%   % * script_test_fcn_Visibility_addObstacle
% - added starter test scripts:
%   % * script_test_fcn_Visibility_removeObstacle
%   % * script_test_fcn_Visibility_3dGraphGlobal
%   % * script_test_fcn_Visibility_3dGraphAddPoints
%   % * script_test_fcn_Visibility_selfBlockedPoints
% - adding debug plotting for visibility fcns. changes made to 
%   % * fcn_Visibility_addObstacle
%   % * fcn_Visibility_removeObstacle
%   % * fcn_Visibility_3dGraphGlobal
%   % * fcn_Visibility_3dGraphAddPoints
%   % * fcn_Visibility_selfBlockedPoints
% - continued cleaning of other BoundedAStar fcns
%   % * fcn_BoundedAStar_polytopesGenerateAllPtsTable
% - created test scripts for other BoundedAStar fcns
%   % * script_test_fcn_BoundedAStar_polytopesGenerateAllPtsTable
%   % * script_test_fcn_BoundedAStar_straightPlanner
%   % * script_test_fcn_BoundedAStar_polytopesNearLine
% - DEPRECATED: fcn_polytopes_generate_all_pts_table
%   % * now fcn_BoundedAStar_polytopesGenerateAllPtsTable
% - DEPRECATED: fcn_algorithm_straight_planner
%   % * now fcn_BoundedAStar_straightPlanner
% - DEPRECATED: fcn_polytope_calculation_polytopes_near_the_line
%   % * now fcn_BoundedAStar_polytopesNearLine
%
% 2025_08_05 by S. Brennan
% - in fcn_BoundedAStar_solveTSPwithWind
%   % * first write of function using fcn_BoundedAStar_solveTSPwithWind
%   %   % as a starter
%   % * got TSP solution intialization working with greedy method, which
%   %   % produces a quick upper bound estimate on sim time
% - In script_test_fcn_BoundedAStar_solveTSPwithWind:
%   % * first write of script 
%   % * using script_test_fcn_BoundedAStar_solveTSPwithWind as starter
%
% 2025_08_06 by K. Hayes
% - continued cleaning BoundedAStar fcns
% - DEPRECATED: fcn_algorithm_generate_cost_graph
%   % * now fcn_BoundedAStar_generateCostGraph 
% - added test scripts:
%   % * script_test_fcn_BoundedAStar_generateCostGraph
%
% 2025_08_06 by S. Brennan
% - in fcn_BoundedAStar_solveTSPwithWind
%   % * TSP working with Djkstra's method. Minor bug found
%
% 2025_08_07 by K. Hayes
% - DEPRECATED: script_test_fcn_algorithm_greedy_planner
%   % * now script_test_fcn_BoundedAStar_greedyPlanner
% - DEPRECATED: fcn_algorithm_greedy_planner
%   % * now fcn_BoundedAStar_greedyPlanner
% - DEPRECATED: script_test_fcn_find_edge_weights
%   % * now script_test_fcn_BoundedAStar_findEdgeWeights
% - DEPRECATED: fcn_find_edge_weights
%   % * now fcn_BoundedAStar_findEdgeWeights
%
% 2025_08_07 by S. Brennan
% - in fcn_BoundedAStar_solveTSPwithWind
%   % * TSP working with Djkstra's method. Prior bug fixed. 
%   % * Added plotting of results
%
% 2025_08_08 by S. Brennan, sbrennan@psu.edu
% - In script_test_fcn_BoundedAStar_reachabilityWithInputs
%   % * Added test scripts to check new output: boundingPolytopeVertices
% - In fcn_BoundedAStar_reachabilityWithInputs
%   % * added boundingPolytopeVertices to outputs
%
% 2025_08_11 by K. Hayes
% - DEPRECATED: script_test_fcn_interpolate_route_spatially
%   % * now script_test_fcn_BoundedAStar_interpolateRouteSpatially
% - DEPRECATED: fcn_interpolate_route_spatially
%   % * now fcn_BoundedAStar_interpolateRouteSpatially
% - DEPRECATED: script_test_fcn_convert_polytope_struct_to_deduped_points
%   % * now script_test_fcn_BoundedAStar_convertPolytopetoDedupedPoints
% - DEPRECATED: fcn_convert_polytope_struct_to_deduped_points
%   % * now fcn_BoundedAStar_convertPolytopetoDedupedPoints
%
% 2025_08_11 by S. Brennan, sbrennan@psu.edu
% - In script_test_fcn_BoundedAStar_reachabilityWithInputs
%   % * Added test scripts to check new output: boundingPolytopeVertices
% - In fcn_BoundedAStar_reachabilityWithInputs
%   % * added boundingPolytopeVertices to outputs
%
% 2025_08_12 by K. Hayes
% - DEPRECATED: fcn_algorithm_create_phantom_goal
%   % * now fcn_BoundedAStar_createPhantomGoal
% - Added script_test_fcn_createPhantomGoal
% - DEPRECATED: fcn_check_reachability
%   % * now fcn_BoundedAStar_checkReachability
% - Added script_test_fcn_checkReachability
%
% 2025_08_13 by K. Hayes
% - DEPRECATED: fcn_interpolate_polytopes_in_time
%   % * now fcn_BoundedAStar_interpolatePolytopesInTime
% - Added script_test_fcn_interpolatePolytopesInTime
% - DEPRECATED: fcn_interpolate_route_in_time
%   % * now fcn_BoundedAStar_interpolateRouteInTime
% - Added script_test_fcn_interpolateRouteInTime
%
% 2025_08_14 by K. Hayes
% - DEPRECATED: fcn_make_facets_from_verts
%	% * now fcn_BoundedAStar_makeFacetsFromVerts
% - added script_test_fcn_BoundedAStar_makeFacetsFromVerts
% - DEPRECATED: fcn_util_load_test_map
% 	% * now fcn_BoundedAStar_loadTestMap
% - added script_test_fcn_BoundedAStar_loadTestMap
% - DEPRECATED: fcn_calculation_points_in_polytopes
%	% * now fcn_BoundedAStar_polytopesPointsInPolytopes
% - added script_test_fcn_BoundedAStar_polytopesPointsInPolytopes
%
% 2025_08_15 by K. Hayes
% - DEPRECATED: fcn_make_timespace_polyhedra_from_polygons
% 	% * now fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons
% - added script_test_fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons
% - DEPRECATED: fcn_make_triangular_surfels_from_facets
% 	% * now fcn_BoundedAStar_makeTriangularSurfelsFromFacets
% - added script_test_fcn_BoundedAStar_makeTriangularSurfelsFromFacets
% - DEPRECATED: fcn_general_calculation_point_to_line_distances_squared
% 	% * now fcn_BoundedAStar_calculatePointToLineDistSquared
% - added script_test_fcn_BoundedAStar_calculatePointToLineDistSquared
%
% 2024_08_15 to 2024_08_16 by S. Brennan
% - In fcn_BoundedAStar_reachabilityWithInputs
%   % * moved meshgrid cacluation into debugging, as it is not used for
%   %   % main outputs - only for debugging
%   % * improved the header description for clarity
%   % * fixed bug where the expansion due to wind disturbance was
%   %   % after the state expansion, instead of prior
%   % * updated function to output intermediate calculations
%   % * moved set simplification steps to PRIOR to states
%
% 2025_08_16 by S. Brennan, sbrennan@psu.edu
% - In script_test_fcn_BoundedAStar_reachabilityWithInputs
%   % * Added test scripts to check new output: cellArrayOfIntermediateCalculations
%
% 2025_08_17 to 2025_08_18 by S. Brennan, sbrennan@psu.edu
% - Added fcn_BoundedAStar_pathCalculationBackToStart
%   % * Given a destination, finds the path and control
%   %   % inputs back to startPoint, such that, if one
%   %   % starts at the startPoint, applies the control inputs, one arrives
%   %   % at the destination.
% - In fcn_BoundedAStar_pathCalculation
%   % * first write of function
%   % * using fcn_BoundedAStar_matrixEnvelopeExpansion as a starter
% - In script_test_fcn_BoundedAStar_pathCalculation
%   % * first write of script 
%   % * using script_test_fcn_BoundedAStar_reachabilityWithInputs as 
%   %   % starter
%
% 2025_08_18 by K. Hayes
% - added script_test_fcn_BoundedAStar_Astar
% - in fcn_BoundedAStar_greedyPlanner
%   % * fixed debug plotting
% - in script_test_fcn_BoundedAStar_AStarBounded
%   % * fixed formatting and debug plotting calls
%
% 2025_08_18 by S. Brennan
% - In fcn_BoundedAStar_Astar
%   % * fixed unrecognized variables bug
% - In fcn_BoundedAStar_pathCalculationBackToStart
%   % first write of function
%   % * using fcn_BoundedAStar_matrixEnvelopeExpansion as a starter
%
% 2025_08_19 by K. Hayes
% - updated all_pts generation to use
%   fcn_BoundedAStar_polytopesGenerateAllPtsTable
% - DEPRECATED: fcn_general_calculation_points_on_lines
%   % * now fcn_BoundedAStar_calculatePointsOnLines
% - added script_test_fcn_BoundedAStar_calculatePointsOnLines
%
% 2025_08_19 by S. Brennan
% - In fcn_BoundedAStar_pathCalculationBackToStart
%   % * completed first end-to-end working version
% - In script_test_fcn_BoundedAStar_pathCalculationBackToStart
%   % * Added working example of backward path calculation
%
% 2025_09_04 by K. Hayes
% - DEPRECATED: fcn_bounding_ellipse_polytope_bounding_box
%   % * now fcn_BoundedAStar_calculateBoundingEllipsePolytopeBoundingBox
% - added script_test_fcn_BoundedAStar_calculateBoundingEllipsePolytopeBoundingBox
%
% 2025_10_03 by K. Hayes
% - In script_test_fcn_Visibility_linePolytopeIntersections
%   % * fixed bug causing assertion failure in DEMO case 1
% - In script_test_fcn_Visibility_clearAndBlockedPointsGlobal
%   % * fixed bug causing Npoly assertion failures in DEMO cases
%   % * fixed bug with missing variables in DEMO case 3
%   % * fixed bug with missing variables in TEST case 1
% - In script_test_fcn_Visibility_removeObstacle
%   % * fixed bug with missing variables in DEMO case 1
% - In script_test_fcn_Visibility_selfBlockedPoints
%   % * fixed bug with missing variables in DEMO case 1
% - In script_test_fcn_Visibility_3dGraphAddPoints
%   % * fixed bug causing assertion failure in DEMO case 1
% - In script_test_fcn_Visibility_3dGraphGlobal
%   % * fixed bug causing assertion failure in DEMO case 1
% - Changed
%   script_test_fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath to
%   script_test_fcn_BoundedAStar_calculateBoundingEllipseMinPerimPa to
%   avoid overlength error
% - In script_test_fcn_BoundedAStar_findEdgeWeights
%   % * fixed bug causing assertion failure in DEMO case 1
% - In script_test_fcn_BoundedAStar_generateCostGraph
%   % * fixed bug causing assertion failure in DEMO case 1
% - In script_test_fcn_BoundedAStar_polytopesNearLine
%   % * fixed bug causing assertion failure in DEMO case 1
%
% 2025_10_06 - S. Brennan
% -- removed addpath calls in many scripts
% -- removed calls to fcn_util_load_test_map, replaced with fcn_BoundedAStar_loadTestMap
% -- added explicit deprecation message to fcn_util_load_test_map
% -- fixed calls to fcn_MapGen_polytopesStatistics, replaced with fcn_MapGen_statsPolytopes
% -- fixed calls to fcn_polytope_editing_shrink_evenly, replace with fcn_MapGen_polytopesShrinkEvenly
%
% 2025_10_07 - S. Brennan
% -- trying to get this working:
%    % *script_test_polytope_canyon_corridor_width_incentive_weighting
% -- removed calls to fcn_visibility_clear_and_blocked_points_global,
%    % replaced with fcn_Visibility_clearAndBlockedPointsGlobal
% -- removed calls to fcn_polytopes_generate_all_pts_table,
%    % replaced with fcn_BoundedAStar_polytopesGenerateAllPtsTable
% -- removed calls to fcn_check_reachability,
%    % replaced with fcn_BoundedAStar_checkReachability
% -- removed calls to fcn_algorithm_generate_cost_graph,
%    % replaced with fcn_BoundedAStar_generateCostGraph
% -- removed calls to fcn_algorithm_generate_dilation_robustness_matrix,
%    % replaced with fcn_BoundedAStar_generateDilationRobustnessMatrix
% -- removed calls to fcn_MapGen_fillPolytopeFieldsFromVertices,
%    % replaced with fcn_MapGen_polytopesFillFieldsFromVertices
% 
% 2025_10_07 - S. Brennan
% -- updated DebugTools_v2025_09_26b
% -- updated MapGenClass_v2025_10_07
% -- added function, plotVgraph, to plot visibility graph
% -- In script_fcn_BoundedAStar_generateDilationRobustnessMatrix
%    % * Merged plotting to create "sequence" for MECC 2025 presentation
%
% 2025_10_10 - K. Hayes
% -- In fcn_Visibility_clearAndBlockedPoints
%    % * fixed bug causing deletion of vgraph edges between adjacent
%    non-obstacle vertices
%
% 2025_10_17 - S. Brennan
% -- In fcn_BoundedAStar_generateDilationRobustnessMatrix
%    % * added full plotting capability including plotting options that
%    %   % allow saving images to file
%    % * fixed bug where edge widths were including stand-alone points
%    % * fixed bug where infinite edge widths were counted as zero corridor
%    %   % widths
%    % * added GeometryClass_v2025_10_20 to simplify 
%    %   % fcn_BoundedAStar_generateDilationRobustnessMatrix
%
% 2025_10_22 - K. Hayes
% -- In script_test_fcn_BoundedAStar_AStarBounded
%    % * fixed bug with start and finish points being incorrectly passed
%    into fcn
%    % * fixed bug causing length assertion failure in demo case 1
% -- In fcn_BoundedAStar_AStarBounded
%    % * replaced reference to
%    fcn_BoundedAStar_calculateBoundingEllipsePolytopeBoundingBox, which is
%    now called fcn_BoundedAStar_calculateBoundingEllipsePolytope
%    % * fixed bug where cur_pt, finish inputs were passed to
%    calculateBoundingEllipsePolytope with the wrong dimensions
% -- In fcn_BoundedAStar_AstarBoundedSetupForTiledPolytopes
%    % * added all_pts generation using
%    fcn_BoundedAStar_polytopesGenerateAllPtsTable instead of manually
% -- In script_test_fcn_BoundedAStar_calculatePointsOnLines
%    % * fixed bug causing assertion failures for all demo cases
%
% 2025_10_28 - S. Brennan
% -- In this demo script:
%    % * Removed to-do items related to visibility calculations, these
%    %   % copied now into newly created VisibilityGraph repo
%
% 2025_10_30 - K. Hayes
% -- In Functions/DEPRECATED
%    % * added deprecation warning messages to all remaining functions
%
% 2025_11_02 by S. Brennan
% - DEPRECATED: fcn_BoundedAStar_loadTestMap
%   % * now fcn_MapGen_loadTestMap 
%   %   % NOTE: this function also deprecated many of data loading files
%   % * function kept in ToMapGen subfolder until move and edits complete
%   % * rewrote function and test script for clarity (prior version was
%   %   % spaghetti coded)
%   % * removed calls to fcn_BoundedAStar_loadTestMap, replaced with
%   %   % fcn_MapGen_loadTestMap in following functions:
%   %   % -- script_animate_dilation_replan
%   %   % -- script_animate_dilation_replan
%   %   % -- script_test_alternate_path_generation
%   %   % -- script_test_polytope_canyon_corridor_width_incentive_weighting
%   %   % -- script_test_polytope_canyon_replan
%   %   % -- script_test_polytope_canyon_replan_with_dilation
%   %   % -- script_test_voronoi_planning
%   %   % -- script_test_voronoi_planning_alt_paths
%   %   % -- script_test_voronoi_planning_alt_paths_from_node
%   %   % -- script_test_voronoi_planning_alt_paths_local
%   %   % -- script_test_voronoi_planning_hill
% - DEPRECATED: fcn_BoundedAStar_generateDilationRobustnessMatrix
%   % * now fcn_Visibility_generateDilationRobustnessMatrix 
%   % * function kept in ToVisibility subfolder until move complete
%   % * replaced fcn_BoundedAStar_generateDilationRobustnessMatrix, 
%   %   % with fcn_Visibility_generateDilationRobustnessMatrix
%   %   % in following functions:
%   %   % -- script_animate_dilation_replan
%   %   % -- script_test_alternate_path_generation
%   %   % -- script_test_polytope_canyon_corridor_width_incentive_weighting
%   %   % -- script_test_polytope_canyon_replan_with_dilation
%   %   % -- script_test_voronoi_compare_vgraph_corridor_width
% - DEPRECATED: fcn_BoundedAStar_polytopesGenerateAllPtsTable
%   % * now fcn_Visibility_polytopesGenerateAllPtsTable 
%   % * function kept in ToVisibility subfolder until move complete
%   % * changed function inputs to have start/finish as optional inputs
%   % * changed function outputs 
%   %   % -- to include start/finish in point listing, 
%   %   % -- label start/end points as 1 and 2 (rather than both 1) 
%   % * replaced fcn_BoundedAStar_polytopesGenerateAllPtsTable, 
%   %   % with fcn_Visibility_polytopesGenerateAllPtsTable
%   %   % in following functions:
%   %   % -- fcn_BoundedAStar_AstarBoundedSetupForTiledPolytopes (untested)
%   %   % -- script_test_fcn_BoundedAStar_Astar (works) <-- Astar code
%   %   % -- script_Path_Planning_testing (untested) <-- core BoundedAStar
%   %   % -- script_animate_dilation_replan (half tested) <-- MECC
%   %   % -- script_test_polytope_canyon_replan_with_dilation (untested)
%   %   % -- script_test_alternate_path_generation (untested)
%   %   % -- script_test_concave_visibility_and_planning (untested)
%   %   % -- script_test_fcn_BoundedAStar_AstarBounded (untested)
%   %   % -- script_test_fcn_BoundedAStar_calculateBoundingEllipsePolytope (untested)
%   %   % -- script_test_fcn_BoundedAStar_convertPolytopetoDedupedPoints.m (untested)
%   %   % -- script_test_fcn_BoundedAStar_countObstaclesInPath (untested)
%   %   % -- script_test_fcn_find_edge_weights (untested)
%   %   % -- script_test_fcn_BoundedAStar_generateCostGraph (untested)
%   %   % -- script_test_fcn_BoundedAStar_greedyPlanner (untested)
%   %   % -- script_test_fcn_BoundedAStar_straightPlanner (untested)
%   %   % -- script_test_fcn_Visibility_removeObstacle (untested)
%   %   % -- script_test_fcn_Visibility_selfBlockedPoints (untested)
%   %   % -- script_test_3d_polytope_canyon (untested)
%   %   % -- script_test_polytope_canyon_replan (untested)
%   %   % -- script_test_fcn_Visibility_clearAndBlockedPointsGlobal (tested)
% - DEPRECATED: fcn_BoundedAStar_clearAndBlockedPoints
%   % * now fcn_Visibility_clearAndBlockedPoints
%   % * function kept in ToVisibility subfolder until move complete
% - DEPRECATED: fcn_BoundedAStar_clearAndBlockedPointsGlobal
%   % * now fcn_Visibility_clearAndBlockedPointsGlobal 
%   % * function kept in ToVisibility subfolder until move complete
% - DEPRECATED: fcn_BoundedAStar_convertPolytopetoDedupedPoints
%   % * now fcn_Visibility_convertPolytopetoDedupedPoints 
%   % * function kept in ToVisibility subfolder until move complete
%   % * NOTE: no idea what this function does!
% - script_test_visibility_graph_modification
%   % * moved to ToVisibility subfolder until move is complete
%   % * renamed to script_demo_visibilityGraphAddRemoveObstacles
% - fcn_Visibility_removeObstacle
%   % * moved to ToVisibility subfolder until move is complete
%   % * updated internal variable naming
% - fcn_Visibility_addObstacle
%   % * moved to ToVisibility subfolder until move is complete
%   % * updated internal variable naming
%
% 2025_11_04 - K. Hayes
% - In this demo script:
%   % * updated DebugTools dependency to Debug_Tools_v2025_11_04c
%
% 2025_11_04 - S. Brennan
% - In this demo script:
%   % * updated DebugTools dependency to Debug_Tools_v2025_11_04c
%
% 2025_11_06 - S. Brennan
% - Moved MapGen files/data out and into MapGen
% - Merged this with repo
% - Updated MapGenClass_v2025_11_06
% - Updated DebugTools_v2025_11_06
%
% 2025_11_13 - S. Brennan
% - set up auto-loading of dependencies using new DebugTools features
% - added new VGraph dependency, moved VGraph functions out of this repo
% - updated script_test_all_functions
% - replaced '_BOUND'+'ASTAR_' with '_BOUNDEDASTAR_' in global variables
% - changed Documentation folder to Documents, for consistency with
%   % template
% -- fixed file naming errors within repo, AStar is preferred over Astar
%    % * from fcn_BoundedAStar_AstarBounded
%    % * to fcn_BoundedAStar_AStarBounded
%    % * from fcn_BoundedAStar_AstarBoundedSetupForTiledPolytopes
%    % * to fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes
% (in fcn_BoundedAStar_polytopePointsInPolytopes)
% - Refactored code to change from structure inputs to vector inputs
% - Refactored code to vectorize outputs
% - Deleted extra figure call in input section
% - Fixed bad function formatting at end
% - Changed variable inputs to names that are more clear or that fit style
%   % standards
%   % from A (structure) to startXY (1x2 vector)
%   % from B (structure) to finishXY (1x2 vector)
%   % fig_num to figNum
%   % throw_error to flagThrowError
%   % edge_check to flagEdgeCheck
%   % Apoly to startPolys
%   % Bpoly to finishPolys
%   % err to flagsAtLeastOnePointIsInPoly
% - Improved plotting
% - Tested funtion - test script works now


% - updated header flags for clearing path, to do fast checking without
%   % skipping
% - updated deprecation warnings so that they only show once:
%   % * fcn_Path_findIntersectionsBetweenTraversals
%   % * fcn_Path_convertPathToTraversalStructure
%   % * fcn_Path_fillOffsetTraversalsAboutTraversal
%   % * fcn_Path_findOrthogonalTraversalVectorsAtStations
%   % * fcn_Path_removePinchPointInTraversal
%   % * fcn_Path_snapPointOntoNearestTraversal
%   % * fcn_Path_findTraversalStationSegment
%   % * fcn_Path_calcSingleTraversalStandardDeviation
%   % * fcn_Path_findOrthogonalHitFromTraversalToTraversal
%   % * fcn_Path_fillRandomTraversalsAboutTraversal
%   % * fcn_Path_convertTraversalXYtoSy
%   % * fcn_Path_findAverageTraversalViaOrthoProjection
%   % * fcn_Path_findClosestPointsToTraversal
%   % * fcn_Path_findTraversalWithMostData
%   % * fcn_Path_newTraversalByStationResampling
%   % * fcn_Path_findCenterlineVoteFromTraversalToTraversal
% - renamed all global variables to _PATH_ instead of
%   cat(2,'_PATH','CLASS_')
% - fixed one instance where _GEOMETRY_ global variable used instead of 
%   % _PATH_
% - moved demo script to its own folder
% - removed deprecated functions and scripts for clean-up into subfolder
% - fixed minor errors in testing scripts. All pass currently.
% (new release)
%
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes
%   % * Fixed bug where the planner returned a route straight through
%   %   % obstacles, or stopped with an index error (bug B001). Needs the
%   %   % VGraph release after VGraph_v2025_11_21 to give correct routes
%   % * Turned off a leftover debug plot (figure 9999)
% - Renamed script_test_fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes
%   % (Astar to AStar), so that script_test_all_functions runs it
% - Added test cases with known routes to it and to
%   % script_test_fcn_BoundedAStar_AStarBounded
% - In script_test_fcn_BoundedAStar_calculateBoundingEllipsePolytope
%   % * Left the start and finish out of the points table
% - In fcn_BoundedAStar_AStarBounded
%   % * Fixed bug in the mode "through or around", which always stopped with
%   %   % an error (bug B002)
% - In fcn_BoundedAStar_straightPlanner
%   % * Replaced a GeomClass function that is no longer on the path with
%   %   % fcn_Path_findSensorHitOnWall
% - Replaced test cases copied from the Laps library, and calls to functions
%   % that were renamed in VGraph and MapGen (fcn_Visibility_ to fcn_VGraph_),
%   % also in 15 exploratory scripts
% - In fcn_BoundedAStar_checkReachability
%   % * Fixed error when called with only the 3 required inputs (bug B003)
% - In fcn_BoundedAStar_generateCostGraph
%   % * Accepts points with 4 columns, as its help says (bug B004)
% - In fcn_BoundedAStar_Astar3d
%   % * Fixed a missing end that kept MATLAB from reading it (bug B005). It
%   %   % also stops now when no goal can be reached
%   % * Fixed the cost with several goals: it could belong to a goal other
%   %   % than the one reached (bug B007)
% - In fcn_Visibility_3dGraphGlobal and fcn_Visibility_3dGraphAddPoints
%   % * Fixed bug where rounding errors blocked some free edges (bug B008)
%   % * Fixed error when two added points see each other (bug B011)
% - In fcn_Visibility_3dGraphAddPoints
%   % * Fixed bug where an edge could go through the inside of an obstacle
%   %   % (bug B012). Needs the new optional last input, time_space_polytopes;
%   %   % without it, a warning is shown
% - In fcn_Visibility_3dGraphGlobal
%   % * Fixed bug where an edge could enter an obstacle through a corner, and
%   %   % an error at times between the time steps (bug B013)
% - Added fcn_Visibility_3dEdgesThroughObstacles, the check that both now use
% - The 3D demo and five 3D scripts call fcn_Visibility_3dGraphGlobal instead of
%   % the deprecated fcn_visibility_graph_3d_global (bug B014)
% - In fcn_MedialAxis_addPointToAdjacencyMatrixAndTriangleChains
%   % * Fixed error when a point is nearest to an existing node (bug B009)
% - In fcn_MedialAxis_replanWrapper
%   % * Fixed bug where the new route could use the blocked corridor (bug B010)
% - Added tests for all 11 fcn_MedialAxis_ functions
% - Sorted the functions by method (names did not change)
%   % * Functions/ToPlannerHelpers: functions that several planners share
%   % * Three functions that only the bounded planner uses are beside it now
%   % * Archive: 23 deprecated functions that no current code calls, off the
%   %   % path until they are reviewed
% - Repaired exploratory scripts that stopped with errors
% - README.md and README3D.md name functions that exist today
% - In this demo script
%   % * Removed the folder Functions_CostCalculation from the path list. It
%   %   % was deleted on 2026_06_23, and the demo stopped with an error
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In script_study_Path_Planning_testing
%   % * Fixed the inputs of fcn_VGraph_clearAndBlockedPoints: a -1 turned
%   %   % concave mode on by mistake. The results did not change
% - In fcn_BoundedAStar_Astar3d
%   % * Fixed bug where a phantom goal was refused by the input check (bug B016)
% - Six 3D scripts in Functions/ToVisibility3D call fcn_BoundedAStar_Astar3d
%   % instead of the deprecated fcn_algorithm_Astar3d, which could report the
%   % cost of another goal than the one reached (bug B015)
%   % * script_study_potential_field_hybrid and its small version run again
% - Gave script_test_fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath its
%   % full name again (65 characters), so that script_test_all_functions finds
%   % it, and added cases with known answers (it only plotted before)
% - In fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath
%   % * Fixed bug where the search limit could be too small when a line meets an
%   %   % obstacle exactly in a corner; the planner could then find no route
%   %   % (bug B017)
% - Four scripts no longer call the deprecated
%   % fcn_algorithm_setup_bound_Astar_for_tiled_polytopes
%   % * script_study_Path_Planning_testing
%   % * script_study_concave_visibility_and_planning
%   % * script_study_basic_map_gen_and_path_planning_starting_in_obstacle, which runs
%   %   % again
%   % * script_study_planning_performed_on_drawn_map (not run: it needs a script that
%   %   % does not exist)
% - Moved 15 more deprecated functions to Archive, which is off the path. No
%   % current code calls them; Archive/README.md lists what replaced each
% - In fcn_BoundedAStar_Astar
%   % * Fixed bug where it never ended when there is no route (bug B018)
%   % * Fixed bug where the cost of the last leg came from the heuristic
%   %   % (bug B019)
% - In fcn_BoundedAStar_generateCostGraph
%   % * Fixed error when a figure number is given (bug B020)
% - Three medial-axis functions and 12 scripts call fcn_BoundedAStar_Astar
%   % instead of the deprecated fcn_algorithm_Astar
% - fcn_BoundedAStar_Astar, fcn_BoundedAStar_Astar3d and
%   % fcn_BoundedAStar_generateCostGraph use the AStar library inside, which is
%   % installed now too (needs AStar_2026_12_24b or newer)
%   % * Routes can change where legs cost more than their length, such as with
%   %   % corridor widths, and with several finishes: they are the cheapest now
% - Three corridor-width scripts weigh the heuristic like the cost (bug B021).
%   % Their routes differ from earlier results, and are the cheapest now
%   % * script_study_polytope_canyon_corridor_width_incentive_weighting
%   % * script_study_polytope_canyon_replan_with_dilation
%   % * script_study_animate_dilation_replan
% - In this demo script
%   % * Moved to the IVSG template's setup: settings in the EDIT HERE sections,
%   %   % and the bootstrap block at the end of the file
%   % * The libraries are listed in dependencies.json now, not here
%   % * PlotRoad and GeomClass are not listed anymore: no code here calls them.
%   %   % They are still installed, because the VGraph library lists them
% - In script_test_all_functions
%   % * Fixed bug where it stopped with an error: it called a DebugTools function
%   %   % that recent releases no longer have (bug B022)
% - 20 functions listen to this repo's own switches for input checks and
%   % debugging, not to MapGen's (bug B023)
% - Internal functions are named fcn_INTERNAL_, as in the template, and the plot
%   % formatting is given its axes
% - Current code calls no deprecated functions anymore. 13 of them, and the
%   % scripts of Functions/OLD_code, moved to Archive, which is off the path
%   % * Six stay in Functions/DEPRECATED: the cost tuning app calls them
% - The test of fcn_BoundedAStar_makePotentialFieldWeightMatrix has its name and
%   % checks known answers
% 2026_12_25 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Four functions have names that start with a verb, as the IVSG template asks.
%   % The old names still work for one release, with a warning
%   % * fcn_BoundedAStar_AStarBounded is now fcn_BoundedAStar_planPath
%   % * fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes is now
%   %   % fcn_BoundedAStar_planPathThroughPolytopes
%   % * fcn_BoundedAStar_polytopeCalculateDualPerimeters is now
%   %   % fcn_BoundedAStar_calculateDualPerimeters
%   % * fcn_BoundedAStar_polytopePointGapLocation is now
%   %   % fcn_BoundedAStar_findGapOfPoint
% - The folder Functions/ToAstar is now Functions/ToAStar
% - The 31 research scripts moved to Studies, named script_study_<topic>
% - In fcn_BoundedAStar_animateTimespacePathPlan
%   % * Asks before replacing a GIF only if it is in the current folder; its
%   %   % test runs now (bug B024)
% - The files of BoundaryXP, which has its own repo, moved to Archive
% - README.md: added installation, directories, dependencies, release notes
% - The six functions directly in Functions take options by name, such as
%   % FigNum=1. Older calls, with the options by position, work as before
% - Four studies load their maps without changing folder (needs
%   % MapGenClass_v2026_12_24 or newer)
% - Repaired two studies: script_study_voronoi_planning_alt_paths_local and
%   % script_study_alternate_path_generation
% - 24 unused data files and one study that cannot run moved to Archive
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Five functions that several planners share are in the PlannerTools library
%   % now, which is installed too (needs PlannerTools_2026_12_26 or newer). The
%   % old names still work for one release, with a warning
%   % * fcn_BoundedAStar_checkReachability. Its number of steps was always the
%   %   % number of points; it is the fewest steps to a finish now
%   % * fcn_BoundedAStar_calculatePointToLineDistSquared
%   % * fcn_BoundedAStar_polytopesNearLine
%   % * fcn_BoundedAStar_countObstaclesInPath
%   % * fcn_Visibility_linePolytopeIntersections
% - In this demo script
%   % * A menu of three demos, in the folder DemoScripts, as in the IVSG
%   %   % template. The two older demos are in Archive/OldDemos
% - Two functions have names that start with a verb, as the IVSG template asks.
%   % The old names still work for one release, with a warning
%   % * fcn_BoundedAStar_Astar is now fcn_BoundedAStar_planPathOnGraph
%   % * fcn_BoundedAStar_Astar3d is now fcn_BoundedAStar_planPathOnGraph3D
% - The folder Functions/ToAStar is gone. The A* search itself is in the AStar
%   % library; the functions that call it are in Functions
%   % * fcn_BoundedAStar_createPhantomGoal and
%   %   % fcn_BoundedAStar_makePotentialFieldWeightMatrix are in Archive
%   % * The cost tuning app is in Studies
% - The nine functions directly in Functions check their inputs with MATLAB's own
%   % functions, and give every plot command its axes
% - Fixed bug B025: fcn_BoundedAStar_planPath and
%   % fcn_BoundedAStar_planPathThroughPolytopes stopped with an error when asked
%   % to plot a map without a route
% - Fixed bug B026: fcn_BoundedAStar_calculateDualPerimeters was wrong for
%   % vertices that do not repeat the first corner
% - Fixed bug B027: fcn_BoundedAStar_straightPlanner could stop, or count a side
%   % as inside, when a path runs along a slanted side. It no longer uses the
%   % PathClass library

% TO-DO:
% 2025_07_28 - Sean Brennan
% -- need to de-spaghetti fcn_BoundedAStar_planPath
% 2025_08_18 - K. Hayes
% -- add 3d formatted all_pts capabilities to
%    fcn_BoundedAStar_polytopesGenerateAllPtsTable
% 2025_11_01 - Sean Brennan
% -- Need to move following into MECC2025 scripts:
%    % * script_study_animate_dilation_replan (core function)
%    % * script_study_alternate_path_generation
%    % * script_study_polytope_canyon_corridor_width_incentive_weighting
%    % * script_study_polytope_canyon_replan
%    % * script_study_polytope_canyon_replan_with_dilation
% - Can deprecate fcn_BoundedAStar_calculatePointsOnLines with Path library?
% - Need to rewrite fcn_BoundedAStar_planPathThroughPolytopes

%% Fixes bad global variables
% fcn_DebugTools_replaceStringInDirectory(pwd, cat(2,'_BOUND','ASTAR_'), '_BOUNDEDASTAR_', ('BoundedAStar'), (-1));
% fcn_DebugTools_replaceStringInDirectory(fullfile(pwd,'Functions'), cat(2,'_BOUND','ASTAR_'), '_BOUNDEDASTAR_', ('BoundedAStar'), (-1));
% fcn_DebugTools_replaceStringInDirectory(fullfile(pwd,'Functions'), '_MAPGEN_', '_BOUNDEDASTAR_', ('BoundedAStar'), (-1));
% fcn_DebugTools_replaceStringInDirectory(fullfile(pwd,'Functions'), '_Visibility_', '_VGraph_', ('BoundedAStar'), (-1));


%% Make sure we are running out of root directory
st = dbstack;
thisFile = which(st(1).file);
[filepath,~,~] = fileparts(thisFile);
repoSettings.StartFolder = pwd; % where MATLAB was, before the cd: the bootstrap says so if it differs
cd(filepath);


%% Settings for this repo (EDIT HERE)
% Everything a repo changes is in this section. The bootstrap block at the
% end of this file reads these settings; it must not be edited.

% Short name of this repo, as used in function names (fcn_BoundedAStar_...)
% and in its environment flags (MATLABFLAG_BOUNDEDASTAR_...). The bootstrap
% sets the two flags every function reads,
% MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS and
% MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG, from this name. (They are spelled
% out here because fcn_DebugTools_testRepoForRelease looks for them as
% text; replace BOUNDEDASTAR in both with the new repo's name, upper case.)
repoSettings.RepoShortName = 'BoundedAStar';

% The MATLAB release this code is tested on. Users on another release are
% warned at install.
repoSettings.ExpectedRelease = '2025b';

% Folders of this repo to add to the MATLAB path
% (the last three hold outside code with its own licenses)
repoSettings.ProjectFolders = {'Functions','DemoScripts','Studies','Data','Test_Fixtures', ...
	'Utilities_gif','Utilities_TriangleRayIntersection','Utilities_streamcolor'};

% Class repos only: set to true to create the Submissions and StudentWork
% folders. Folders go on the path only if listed in ProjectFolders above
% (for example 'Assignments' or 'Submissions')
repoSettings.FlagClassRepo = false;

% Dependencies: the GitHub repos this repo needs are listed in the file
% dependencies.json at the repo root, not here (see README.md,
% "Dependencies", for its format).


%% Settings for installed libraries (EDIT HERE)
% (none: the libraries' defaults are used)


%% START OF STANDARD INSTALLER CODE %%%%%%%%%
% Only the two flag names below carry the repo's short name; replace
% "BoundedAStar" in both when starting a new repo.

%%% Clear paths and folders, if needed
if 1==1
	clear flag_BoundedAStar_Folders_Initialized
end

if 1==0
	fcn_INTERNAL_clearUtilitiesFromPathAndFolders;
end

if 1==0
	% Resets all paths to factory default
	restoredefaultpath;
end


% Do we need to set up the work space?
if ~exist('flag_BoundedAStar_Folders_Initialized','var') || 0==flag_BoundedAStar_Folders_Initialized
	fcn_INTERNAL_setupWorkspace(repoSettings);
	flag_BoundedAStar_Folders_Initialized = 1;
else
	fprintf(1,'Skipping installs as it appears this was completed previously in this session.\n');
end

%%%% END OF STANDARD INSTALLER CODE %%%%%%%%%


%% Check if repo is ready for release
% Slow: runs every test script in the repo. Use before a release only. It
% needs DebugTools, which a repo with an empty dependency list does not
% install: it is installed here first, only for this check.
if 1==0
	if ~exist('fcn_DebugTools_testRepoForRelease','file')
		fcn_INTERNAL_installLibraries({}, {});
	end
	figNum = 999999;
	repoShortName = ['_' repoSettings.RepoShortName '_'];
	fcn_DebugTools_testRepoForRelease(repoShortName, (figNum));
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 
%    _____      _   _   _                _____ _             _           _ 
%   / ____|    | | | | (_)              / ____| |           | |         | |
%  | |  __  ___| |_| |_ _ _ __   __ _  | (___ | |_ __ _ _ __| |_ ___  __| |
%  | | |_ |/ _ \ __| __| | '_ \ / _` |  \___ \| __/ _` | '__| __/ _ \/ _` |
%  | |__| |  __/ |_| |_| | | | | (_| |  ____) | || (_| | |  | ||  __/ (_| |
%   \_____|\___|\__|\__|_|_| |_|\__, | |_____/ \__\__,_|_|   \__\___|\__,_|
%                                __/ |                                     
%                               |___/                                      
% See http://patorjk.com/software/taag/#p=display&f=Big&t=Getting%20Started
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

disp('Welcome to the demo code for the BoundedAStar library!')

%% The demo menu
% A menu, in its own figure, of the demos in the DemoScripts folder
% (fcn_BoundedAStar_demoMenu, in Functions): click a demo, or type its
% number. Each says about how long it takes. Each demo is one script that
% plays its work as panels in one figure, named with the demo's number
% (rules: the Templates repo's Documentation_Templates_DemoScripts.md, at
% https://github.com/ivsg-psu/Errata_MATLAB_Templates). The menu runs
% it in the base workspace, so its results are there afterward, then
% prints the one line that runs it outside the menu, so it can be copied.
% Enter runs the next demo not yet shown; "Play all" runs every demo not
% yet shown; "Start over" clears the "shown" marks; "Close" (or q) closes
% the menu. The menu remembers which demos were shown in
% Data/answersSoFar_BoundedAStar_demo.mat (git-ignored). It needs a person,
% so it is skipped when MATLAB was started with -batch, unless a test
% gives it answers in advance (see below).

% EDIT HERE: false skips the menu (for example, to only install)
flagShowDemoMenu = true;

% EDIT HERE: the demos, one row each: the script's name (in DemoScripts),
% its title, and about how long it takes. This is the only list of demos.
demoList = {
	'script_demo_BoundedAStar_boundedSearch', 'Plan around obstacles, searching only near the line', 'about 25 s';
	'script_demo_BoundedAStar_plannerModes', 'Around, or through? The four planner modes', 'about 25 s';
	'script_demo_BoundedAStar_movingWall', 'Plan past a moving wall, with time as the third axis', 'about 35 s';
	};

if flagShowDemoMenu
	% Under matlab -batch no one can click, so the menu is skipped, unless
	% a test has given the answers in MATLABFLAG_BOUNDEDASTAR_DEMO_MENU_RESPONSES
	% (for example '3|q': run demo 3, then close; '' between two bars is
	% Enter). Answers given that way never read or write the memory file,
	% so a test leaves a person's marks as they were.
	menuResponses = getenv('MATLABFLAG_BOUNDEDASTAR_DEMO_MENU_RESPONSES');
	if batchStartupOptionUsed && isempty(menuResponses)
		fprintf(1,'The demo menu is skipped: MATLAB was started with -batch, so no one can answer it.\n');
	else
		if isempty(menuResponses)
			menuMemoryFile = fullfile(filepath, 'Data', 'answersSoFar_BoundedAStar_demo.mat');
		else
			menuMemoryFile = '';
		end
		fcn_BoundedAStar_demoMenu(demoList, MenuTitle=sprintf('%s demos', repoSettings.RepoShortName), ...
			MemoryFile=menuMemoryFile, Responses=menuResponses);
	end
end

%% Functions follow
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   ______                _   _
%  |  ____|              | | (_)
%  | |__ _   _ _ __   ___| |_ _  ___  _ __  ___
%  |  __| | | | '_ \ / __| __| |/ _ \| '_ \/ __|
%  | |  | |_| | | | | (__| |_| | (_) | | | \__ \
%  |_|   \__,_|_| |_|\___|\__|_|\___/|_| |_|___/
%
% See: https://patorjk.com/software/taag/#p=display&f=Big&t=Functions
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%§

%% IVSG BOOTSTRAP v1.8 (2026-12-23) BEGIN %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Copy this block verbatim from Errata_MATLAB_Templates. Do not edit it:
% everything a repo changes is in "Settings for this repo (EDIT HERE)" at
% the top of this file. A newer version of this block is copied over the
% whole block, from BEGIN to END.
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% function fcn_INTERNAL_clearUtilitiesFromPathAndFolders
function fcn_INTERNAL_clearUtilitiesFromPathAndFolders
% Clear out the variables
clear global flag* FLAG*
clear flag*
clear path

% Clear out any path directories under Utilities. pathsep is ';' on
% Windows and ':' on Mac and Linux
path_dirs = regexp(path,pathsep,'split');
utilities_dir = fullfile(pwd,filesep,'Utilities');
for ith_dir = 1:length(path_dirs)
    utility_flag = strfind(path_dirs{ith_dir},utilities_dir);
    if ~isempty(utility_flag)
        rmpath(path_dirs{ith_dir});
    end
end

% Delete the Utilities folder, to be extra clean!
if  exist(utilities_dir,'dir')
    [status,message,message_ID] = rmdir(utilities_dir,'s');
    if 0==status
        error('Unable remove directory: %s \nReason message: %s \nand message_ID: %s\n',utilities_dir, message,message_ID);
    end
end

end % Ends fcn_INTERNAL_clearUtilitiesFromPathAndFolders

%% function fcn_INTERNAL_checkForPriorDebugInstall
function [flag_previousInstallFound, func_handle_autoInstallRepos] = fcn_INTERNAL_checkForPriorDebugInstall

% Initialize default outputs
flag_previousInstallFound = false;
func_handle_autoInstallRepos  = [];

% Look in the Utilities folder for installed DebugTools releases: folders
% only, named DebugTools_<date>, such as DebugTools_2026_12_05
utilitiesFolderSearch = fullfile(pwd,'Utilities');
if exist(utilitiesFolderSearch,'dir')
	listing = dir(fullfile(utilitiesFolderSearch,'DebugTools_*'));
	listing = listing([listing.isdir]);

	% Were any DebugTools installs found?
	if ~isempty(listing)
		% Pick the newest by the date in the folder name, not by
		% alphabetical order: an old DebugTools_v2023_01_18 sorts after
		% DebugTools_2026_12_05. A letter after the date (2026_12_04b)
		% counts as newer than the date alone.
		folderNames = {listing.name};
		sortKeys = cell(size(folderNames));
		for ith_name = 1:length(folderNames)
			dateParts = regexp(folderNames{ith_name}, '(\d{4})[_.](\d{2})[_.](\d{2})([a-z]?)', 'tokens', 'once');
			if isempty(dateParts)
				sortKeys{ith_name} = '';
			else
				sortKeys{ith_name} = cat(2, dateParts{:});
			end
		end
		[~, sortOrder] = sort(sortKeys);

		% Use the newest release that holds the installer. An old one (such
		% as a DebugTools_v2023_... folder left by the 2023 zip installer)
		% may not have it; if none has it, Installer/ is used instead.
		for ith_folder = flip(sortOrder)
			mostRecentDebugInstall = fullfile(utilitiesFolderSearch, folderNames{ith_folder}, 'Functions');
			if exist(fullfile(mostRecentDebugInstall,'fcn_DebugTools_autoInstallRepos.m'),'file')
				flag_previousInstallFound = true; % Mark flag that it was found

				currentFolder = pwd; % Save the current folder

				cd(mostRecentDebugInstall); % Move into the utilities folder

				% Create the function handle
				func_handle_autoInstallRepos = @fcn_DebugTools_autoInstallRepos;

				% Return to the root directory
				cd(currentFolder);
				break;
			end
		end
	end
end
end % Ends fcn_INTERNAL_checkForPriorDebugInstall


%% function fcn_INTERNAL_checkForAutoinstall
function [flag_previousInstallFound, func_handle_autoInstallRepos] = fcn_INTERNAL_checkForAutoinstall

flag_previousInstallFound = false;

% Navigate to the Utilities directory
autoinstallFolderSearch = fullfile(pwd,'Installer');
if exist(autoinstallFolderSearch,'dir')
	flag_previousInstallFound = true;% Set flag to indicate it was found
	currentFolder = pwd; % Save the current folder
	cd(autoinstallFolderSearch); % Move into the Installer folder
	func_handle_autoInstallRepos = @fcn_DebugTools_autoInstallRepos; % Create function handle
	cd(currentFolder); % Return to the root directory
end
end % fcn_INTERNAL_checkForAutoinstall

%% fcn_INTERNAL_setupWorkspace
function fcn_INTERNAL_setupWorkspace(repoSettings)

%% Check the repo's folder first
% Before the install, so that a folder the installer cannot work in gets a
% clear message, not an error from inside the installer. First, which folder
% this is, and whether a cloud service is syncing it (warnings only: they
% never stop or wait)
if isfield(repoSettings,'StartFolder')
	startFolder = repoSettings.StartFolder;
else
	startFolder = pwd; % a demo script older than main demo v1.8 does not record it
end
fcn_INTERNAL_checkRepoLocation(pwd, startFolder);
fcn_INTERNAL_checkWorkingPath(pwd);

%% Install dependencies
% The repos this repo needs are listed in dependencies.json at its root.
% Only direct dependencies are listed there: each library lists its own,
% and the installer installs those too. When the list is not empty, the
% installer installs DebugTools first, then the list. When the list is
% empty ([]), nothing is installed at all, and the repo runs on its own
% folders and MATLAB (bootstrap v1.6). So a repo whose own code calls
% DebugTools functions lists DebugTools like any other library, or better,
% replaces those calls with MATLAB's own functions (bootstrap v1.8).
[dependencyURLs, dependencySubfolders, dependencyNames] = fcn_INTERNAL_readDependencyList(fullfile(pwd,'dependencies.json'));
if isempty(dependencyNames)
	fprintf(1,'This %s repo needs no libraries (dependencies.json is empty): nothing to install.\n', repoSettings.RepoShortName);
else
	% DebugTools is named first, and only once if it is listed too. It is
	% known by its URL, as in the installer
	flagIsDebugTools = contains(dependencyURLs, 'DebugTools', 'IgnoreCase', true);
	fprintf(1,'This %s repo needs (dependencies.json): %s\n', repoSettings.RepoShortName, ...
		strjoin([{'DebugTools'}, dependencyNames(~flagIsDebugTools)], ', '));
	fcn_INTERNAL_installLibraries(dependencyURLs, dependencySubfolders);
end

%% Class repos only: create the Submissions and StudentWork folders
% Done before the path is set, so that Submissions exists when it is added
if repoSettings.FlagClassRepo
	if ~exist(fullfile(pwd,'Submissions'),'dir')
		mkdir('Submissions');
	end
	if ~exist(fullfile(pwd,'StudentWork'),'dir')
		mkdir('StudentWork');
	end
end

% Add this repo's folders to the path. ProjectFolders is the only list of
% folders put on the path, including class folders such as Assignments
this_project_folders = repoSettings.ProjectFolders;
fprintf(1,'\tAdding this project folders to the path: \n');
for ith_folder = 1:length(this_project_folders)
	thisFolder = this_project_folders{ith_folder};
	fprintf(1,'\t\tAdding subfolder: %s\n',thisFolder);
end
if exist('fcn_DebugTools_addSubdirectoriesToPath','file')
	fcn_DebugTools_addSubdirectoriesToPath(pwd,this_project_folders)
else
	% No DebugTools (an empty dependency list): MATLAB's own addpath, each
	% folder with its subfolders
	for ith_folder = 1:length(this_project_folders)
		thisFolder = fullfile(pwd, this_project_folders{ith_folder});
		if exist(thisFolder,'dir')
			addpath(genpath(thisFolder));
		end
	end
end

% Take off the path any folders that could hide this repo's functions
% (other repos' library copies, older releases, same-named functions).
% This session only: restarting MATLAB gives back the usual path. The
% check keeps this working with a DebugTools older than the function.
% Report="oneLine" has DebugTools say in one line what it took off. An
% offline computer may still have a DebugTools older than 2026_12_12,
% which stops with an error on Report before doing anything: then the call
% is made without it. Any other error simply happens again in that call.
% With no DebugTools (an empty dependency list) this step is skipped.
if exist('fcn_DebugTools_cleanPath','file')
	try
		fcn_DebugTools_cleanPath(RepoRoot=pwd, Report="oneLine");
	catch
		fcn_DebugTools_cleanPath(RepoRoot=pwd);
	end
end


%% Set environment flags for input checking in this library
% These are values to set if we want to check inputs or do debugging
upperName = upper(repoSettings.RepoShortName);
setenv(sprintf('MATLABFLAG_%s_FLAG_CHECK_INPUTS',upperName),'1');
setenv(sprintf('MATLABFLAG_%s_FLAG_DO_DEBUG',upperName),'0');


%% Set up warnings
thisVersion = version('-release');
thisVersionYear = str2double(thisVersion(1:4));
expectedRelease = repoSettings.ExpectedRelease;
expectedYear = str2double(expectedRelease(1:4));

% Confirm that this is the expected release
if ~strcmpi(thisVersion,expectedRelease)

	% Save current backtrace state, turn it off, issue the warning, then restore
	saved = warning("query","backtrace");
	warning("off","backtrace");
	if thisVersionYear<expectedYear
		warning('Expected MATLAB release %s, but found older release %s instead.',expectedRelease,thisVersion);
		fcn_INTERNAL_printRed('Many errors may be introduced by using an older MATLAB version.\n Users of out-of-date versions are far more likely to face additional challenges in running this code.\n');
	else
		warning('Expected MATLAB release %s, but found release %s instead.',expectedRelease,thisVersion);
		fcn_INTERNAL_printRed('Other versions have not been tested yet but should work.\nPlease report any code discrepancies so that the code can remain up-to-date!\n');
	end
	warning(saved);
	fcn_INTERNAL_waitForKey;
end

end % Ends fcn_INTERNAL_setupWorkspace

%% fcn_INTERNAL_installLibraries
function fcn_INTERNAL_installLibraries(dependencyURLs, dependencySubfolders)
% Installs DebugTools, then the listed libraries, with the newest installer
% to hand: the one in the newest Utilities/DebugTools_* release that has
% it, else the copy in Installer/. With empty lists it installs DebugTools
% alone (the release check uses this, as it needs DebugTools).
[flag_previousDebugFound, func_handle_autoInstallReposDebug] = fcn_INTERNAL_checkForPriorDebugInstall;
[flag_previousAutoinstallFound, func_handle_autoInstallReposAutoinstall] = fcn_INTERNAL_checkForAutoinstall;

if ~flag_previousDebugFound && ~flag_previousAutoinstallFound
	error('Installers are missing. Irrecoverable error!');
else
	% Decide which autoInstaller to use, defaulting to the most recent
	% one
	if flag_previousDebugFound
		func_handle_autoInstallRepos = func_handle_autoInstallReposDebug;
	else
		func_handle_autoInstallRepos = func_handle_autoInstallReposAutoinstall;
	end
end

% Clear prior global variable flags
clear global FLAG_*

% Call the function to do the install. Offline (or near GitHub's hourly
% limit), the installer itself uses the newest installed release of each
% library, and stops with one error listing any that are missing.
func_handle_autoInstallRepos(dependencyURLs, dependencySubfolders, (0), (-1));
end % Ends fcn_INTERNAL_installLibraries

%% fcn_INTERNAL_printRed
function fcn_INTERNAL_printRed(messageText)
% Prints a warning's explanation in red with DebugTools' cprintf when it
% is installed; else in plain text (an empty dependency list installs no
% DebugTools)
if exist('fcn_DebugTools_cprintf','file')
	fcn_DebugTools_cprintf('*red', messageText);
else
	fprintf(1, messageText);
end
end % Ends fcn_INTERNAL_printRed

%% fcn_INTERNAL_checkRepoLocation
function fcn_INTERNAL_checkRepoLocation(repoFolder, startFolder)
% Says which folder the demo runs from, so that a second or older copy run
% by mistake is noticed, and warns when that folder is inside a
% cloud-synced one. It only prints: it never stops the demo or waits for a
% key, so it cannot get in the way when time is short (bootstrap v1.7).
fprintf(1,'Running from this folder: %s\n', repoFolder);
if ~strcmpi(startFolder, repoFolder)
	fprintf(1,'\tMATLAB''s current folder was different: %s\n', startFolder);
	fprintf(1,'\tIt has been changed to the folder above. If that is not the copy you meant to run, open the demo script in the copy you want and run it there.\n');
end

syncService = fcn_INTERNAL_findSyncService(repoFolder);
if ~isempty(syncService)
	saved = warning("query","backtrace");
	warning("off","backtrace");
	warning(['This repo is inside a folder that %s keeps in sync: %s\n' ...
		'%s changes files while you work, so git can show nearly every file ' ...
		'as changed, and pulls can fail. The demo goes on, but please clone ' ...
		'the repo again into a folder outside %s, for example C:\\GitHub, and ' ...
		'work in that copy.'], syncService, repoFolder, syncService, syncService);
	warning(saved);
end
end % Ends fcn_INTERNAL_checkRepoLocation

%% fcn_INTERNAL_findSyncService
function syncService = fcn_INTERNAL_findSyncService(thisFolder)
% The name of the cloud service that syncs this folder, or '' for none. A
% folder counts as synced when a folder in its path is named as the
% service names its own, or when it is inside a folder that Windows lists
% in the OneDrive environment variables. Uses only MATLAB's own functions.
syncService = '';

% Each service, and the names it gives its folders (whole folder names, so
% a repo called "DropboxTools" or "ToolBox" is not taken for one)
serviceNames = {
	'OneDrive',     '^OneDrive([ -].*)?$';                 % "OneDrive - Penn State"; "OneDrive-PennState" on a Mac
	'Dropbox',      '^Dropbox([ -]*\(.*\))?$';             % "Dropbox (Personal)"
	'Google Drive', '^(Google ?Drive([ -].*)?|My Drive)$'; % "GoogleDrive-name@..." on a Mac
	'iCloud Drive', '^(iCloud ?Drive|Mobile Documents|com~apple~CloudDocs)$';
	'Box',          '^Box( Sync|-.*)?$'};                  % "Box-Box" on a Mac
folderNames = regexp(thisFolder, '[\\/]+', 'split');
for ith_service = 1:size(serviceNames,1)
	if any(~cellfun(@isempty, regexpi(folderNames, serviceNames{ith_service,2}, 'once')))
		syncService = serviceNames{ith_service,1};
		return;
	end
end

% OneDrive can sync a folder of any name; Windows lists its folders here
for variableName = {'OneDrive','OneDriveCommercial','OneDriveConsumer'}
	syncedFolder = regexprep(getenv(variableName{1}), '[\\/]+$', '');
	if ~isempty(syncedFolder) && (strcmpi(thisFolder, syncedFolder) || ...
			startsWith(thisFolder, [syncedFolder filesep], 'IgnoreCase', true))
		syncService = 'OneDrive';
		return;
	end
end
end % Ends fcn_INTERNAL_findSyncService

%% fcn_INTERNAL_checkWorkingPath
function fcn_INTERNAL_checkWorkingPath(thisPath)
% Checks the folder the repo is in, before anything is installed, so the
% warning comes first even if something later fails. Uses only MATLAB's
% own functions, because DebugTools may not be installed yet.
% - A minus sign in the path (a plain "git clone" of a repo named
%   ivsg-psu-... gives one in the repo's own folder name) or a space may
%   cause errors in some functions: a warning, then a wait for a key.
%   (Installers older than DebugTools_2026_12_14 stop with "Invalid use of
%   operator." in a folder whose name has a minus sign.)
saved = warning("query","backtrace");
warning("off","backtrace");
if contains(thisPath,'-')
	warning(['A minus sign was found in the path: %s\n' ...
		'Minus signs in folder names can cause errors in some functions, and ' ...
		'installers older than DebugTools_2026_12_14 stop on them. Please ' ...
		'consider renaming the folder (for example, replace each - with _).'], thisPath);
	fcn_INTERNAL_waitForKey;
end
if contains(thisPath,' ')
	warning(['A space was found in the path: %s\n' ...
		'Spaces in folder names can cause errors in some functions. Please ' ...
		'consider moving the repo into a folder that has no spaces in its path.'], thisPath);
	fcn_INTERNAL_waitForKey;
end
warning(saved);
end % Ends fcn_INTERNAL_checkWorkingPath

%% fcn_INTERNAL_waitForKey
function fcn_INTERNAL_waitForKey
% Waits for a key after a warning, so it can be read. Started with -batch,
% MATLAB has no one to press a key (and pause with no arguments stops with
% an error there), so it goes on at once.
if batchStartupOptionUsed
	return;
end
fprintf(1,'Press any key to continue.\n');
pause;
end % Ends fcn_INTERNAL_waitForKey

%% fcn_INTERNAL_readDependencyList
function [dependencyURLs, dependencySubfolders, dependencyNames] = fcn_INTERNAL_readDependencyList(listFile)
% Reads dependencies.json, the list of the repos this repo needs. Uses
% only MATLAB's own jsondecode, because DebugTools may not be installed
% yet. The file holds a list, [] when there are none, such as:
%   [ {"Name": "PathClass",
%      "URL": "https://github.com/ivsg-psu/PathPlanning_PathTools_PathClassLibrary",
%      "Subfolders": ["Functions", "Data"]} ]
% A missing file counts as an empty list.
dependencyURLs = {};
dependencySubfolders = {};
dependencyNames = {};
if ~exist(listFile,'file')
	return;
end

dependencyList = jsondecode(fileread(listFile));

% jsondecode gives a struct array when every entry has the same fields,
% and a cell array of structs when they differ: make both a cell array
if isstruct(dependencyList)
	dependencyList = num2cell(dependencyList);
elseif ~iscell(dependencyList) && ~isempty(dependencyList)
	error('%s must hold a list of entries, [] when there are none.', listFile);
end

for ith_repo = 1:length(dependencyList)
	thisEntry = dependencyList{ith_repo};
	if ~isstruct(thisEntry) || ~all(isfield(thisEntry,{'Name','URL','Subfolders'}))
		error('Entry %d of %s needs the fields Name, URL and Subfolders.', ith_repo, listFile);
	end
	dependencyNames{ith_repo} = thisEntry.Name; %#ok<AGROW>
	dependencyURLs{ith_repo} = thisEntry.URL; %#ok<AGROW>
	% One subfolder decodes as text, several as a cell array: make both a
	% row cell array
	dependencySubfolders{ith_repo} = reshape(cellstr(thisEntry.Subfolders),1,[]); %#ok<AGROW>
end
end % Ends fcn_INTERNAL_readDependencyList

%% IVSG BOOTSTRAP v1.8 (2026-12-23) END %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
