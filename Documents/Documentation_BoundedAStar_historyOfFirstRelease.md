# History of release BoundedAStar_2026_12_26

The entries of 2026-12-23 to 2026-12-26 from the top of `script_demo_BoundedAStar.m`, moved here at the release. The notes for users are in `README.md`, "Release notes". Older entries are still in the script.

```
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
```
