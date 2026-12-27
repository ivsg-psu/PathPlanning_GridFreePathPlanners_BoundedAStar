# Design: moving BoundedAStar's supporting functions to the method repos

*The plan for W004, answering the Kit's request REQ__Kit_W097. The first five functions moved to PlannerTools on 2026-12-26. On 2026-12-23 the functions were sorted into staging folders inside this repo (section 6); no name changed.*

**Status:** all moves are done since 2026-12-27; what is left is taking away the old names, at the release after BoundedAStar_2026_12_27 (Q057). Drafted by Claude 2026-12-22; Sean answered its questions on 2026-12-23. The homes in "Review now" are approved (Q045 to Q048, 2026-12-25).

## Review now

Nothing waits for review. The table is the plan that Sean approved on 2026-12-25, with the answers of 2026-12-26 (Q051, Q052). The tables in sections 2 to 5 are older; where they differ, this one is right.

**What is left in the staging folders** (2026-12-27): nothing.

| Folder | Holds | Goes to | What it waits for |
|---|---|---|---|
| `ToAStar/` | nothing: emptied on 2026-12-26 | | done |
| `ToPlannerHelpers/` | nothing: emptied on 2026-12-26 (W026) | | done |
| `ToVisibility3D/` | the 3 functions `fcn_Visibility_3d…` are gone since 2026-12-27 (W030) | VGraph | done |
| `ToVisibility3D/` | the 7 timespace functions are gone since 2026-12-27 (W031) | Timespace | done |
| `ToMedialPlanner/` | nothing: gone since 2026-12-26 (W031) | | done |
| `ToStraightPlanner/` | nothing: gone since 2026-12-27 (W032) | | done |

The repo had 38 functions of its own when this table was made. "Shared" means that two or more planners use them.

| Group | Functions | Proposed home | State | Question |
|---|---|---|---|---|
| Bounded A\* | `planPath`, `planPathThroughPolytopes`, `calculateDualPerimeters`, `findGapOfPoint`, `calculateBoundingEllipseMinPerimPath`, `calculateBoundingEllipsePolytope` | stay here | in place | Q045 |
| A\* | `planPathOnGraph` (was `Astar`), `planPathOnGraph3D` (was `Astar3d`), `generateCostGraph` | the AStar repo does the work; these stay here and call it | done; in `Functions/` since 2026-12-26 | Q045 |
| A\* extras | `createPhantomGoal`, `makePotentialFieldWeightMatrix` | nowhere: in `Archive/AStarExtras/` | done 2026-12-26 (W029) | Q045 |
| Visibility in 3D | `3dGraphGlobal`, `3dGraphAddPoints`, `3dEdgesThroughObstacles` | VGraph | done 2026-12-27 (W030), release VGraph_v2026_12_26; now `fcn_VGraph_3d…` | Q045 |
| Medial axis | 11 functions `fcn_MedialAxis_…` | the new repo MedialAxis | done 2026-12-26 (W031), release MedialAxis_2026_12_26. The names did not change, so no old-name files are left here: they would hide the library's functions | Q045, Q052 |
| Timespace | 7 functions `fcn_BoundedAStar_…` | the new repo Timespace | done 2026-12-27 (W031), release Timespace_2026_12_27; now `fcn_Timespace_…`. Four studies went with them (Q055) | Q045, Q052 |
| Straight planner | `straightPlanner` | PlannerTools | done 2026-12-27 (W032), release PlannerTools_2026_12_27; now `fcn_PlannerTools_planStraightPath` | Q051 |
| **Shared** | `checkReachability`, `linePolytopeIntersections` | **PlannerTools**, a new repo (Q046, Q048) | done 2026-12-26 (W026) | Q046 |
| **Shared** | `calculatePointToLineDistSquared` | **PlannerTools**, a new repo (Q046, Q048) | done 2026-12-26 (W026) | Q046 |
| **Shared** | `polytopesNearLine` | **PlannerTools**, a new repo (Q046, Q048) | done 2026-12-26 (W026) | Q046 |
| **Shared** | `countObstaclesInPath` | **PlannerTools**, a new repo (Q046, Q048) | done 2026-12-26 (W026) | Q046 |

- **Q045** Are these homes right? (Sean: A, yes. Each move still needs its own go.)
- **Q046** Where do the shared functions go? (Sean: B, one new repo for planner helpers.)
- **Q047** May the first move start? (Sean: A, yes. With Q046 B this became one request to the Kit, REQ_BoundedAStar_W026, for the new repo, instead of three to VGraph, GeomClass and MapGen.)
- **Q048** Its name? (Sean: B, `PathPlanning_GridFreePathPlanners_PlannerTools`, functions `fcn_PlannerTools_…`.)

**The first move is done** (2026-12-26): release PlannerTools_2026_12_26 is in `dependencies.json`, all code here calls it, and the five old names pass their calls on. **The weakest point:** whether code outside this repo uses the old names was not checked; they go at the release after BoundedAStar_2026_12_27 (Q057).

## 1. What it is for

Many functions in BoundedAStar serve other path-planning methods. Each should live in the repo of its method, under a name that fits, and no caller should break.

As the Kit's request reports Sean's decision of 2026-12-20 (KIT-D065; not checked with Sean in this repo's chat): BoundedAStar plans, each repo's own agent later makes its own changes, and BoundedAStar keeps the old names as wrappers until every receiving repo reports Done.

**The weakest point of this plan:** nothing has been run. The siblings' agents checked their rows by reading (section 4.9), and MapGen and GeomClass have not been asked.

## 2. The dependency map

**The full map is in [Documentation_BoundedAStar_functionMoves_map.md](Documentation_BoundedAStar_functionMoves_map.md):** each of the 94 functions, what it calls and what calls it.

**How it was made** (so that it can be made again after a move and compared):
- A MATLAB script reads all 177 `.m` files and the code inside the one app (`app_gui_cost_function_tuning_front_end.mlapp`). It is kept on Sean's PC, in Claude's work folder: `Project_BoundedAStar\scratch\claudeRun_w004DependencyMap.m`.
- It cuts away comments, then looks for function names twice: in the code, and inside quotes. The second search finds names built or mentioned in text.
- It checks each name against this repo and the six libraries the demo installs (releases of 2026-12-22: DebugTools_2026_12_14, MapGenClass_v2025_11_21, VGraph_v2025_11_21, PathClass_v2026_06_01, PlotRoad_v2026_12_20, GeometryClass_v2026_06_01), and since 2026-12-24 against the seventh, AStar_2026_12_24c.
- To compare: run it again and look at the git difference of the map file. A move should change only the lines of the functions that moved and their callers.

**Names built in text:** no planner function is called through `feval`, `evalc`, `str2func`, `startsWith` or a function handle. The exceptions are the installer (a function handle in both demo scripts) and `script_test_all_functions.m`, which builds test names from the file listing: **a function or test that is renamed without its partner is silently skipped** (this is W003).

**What the map cannot see:** calls from other repos into this one. The six installed libraries were searched: none calls a function that exists only here, except VGraph's own deprecated copies. The siblings were not (Q014).

| Folder | Functions | With a matching test |
|---|---|---|
| `Functions/` | 3 | 2 |
| `Functions/ToAstar/` | 5 | 4 |
| `Functions/ToStraightPlanner/` | 8 | 7 |
| `Functions/ToMedialPlanner/` | 11 | 0 |
| `Functions/ToVisibility3D/` | 11 | 10 |
| `Functions/DEPRECATED/` | 56 | 10 |

**Since 2026-12-25 (W024):** the names below are the old ones for `AStarBounded` (now `planPath`), `AStarBoundedSetupForTiledPolytopes` (`planPathThroughPolytopes`), `polytopeCalculateDualPerimeters` (`calculateDualPerimeters`) and `polytopePointGapLocation` (`findGapOfPoint`). The study scripts are in `Studies/`.

**Since 2026-12-24 (W024):** `Functions/DEPRECATED/` holds 6 functions, which only the tuning app calls. All other old functions are in `Archive/`, and no current script calls an old name. Where the tables below name scripts under "Old name still called by", that is over.

## 3. What is broken before any move

These calls fail today, whatever is moved. They matter here because a test that already fails cannot show that a move broke something.

**Eight names are called but exist nowhere** in this repo or the six libraries:

| Missing name | Called by current code | Likely replacement (a guess from the names) |
|---|---|---|
| `fcn_Visibility_clearAndBlockedPointsGlobal` | 14 scripts | `fcn_VGraph_clearAndBlockedPointsGlobal` |
| `fcn_Visibility_polytopesGenerateAllPtsTable` | 12 scripts | `fcn_VGraph_polytopesGenerateAllPtsTable` |
| `fcn_Visibility_generateDilationRobustnessMatrix` | 5 scripts | `fcn_VGraph_generateDilationRobustnessMatrix` |
| `fcn_Visibility_clearAndBlockedPoints` | 2 scripts | `fcn_VGraph_clearAndBlockedPoints` |
| `fcn_Visibility_plotVGraph` | deprecated code only | `fcn_VGraph_plotVGraph` |
| `fcn_MapGen_polytopesShrinkFromEdges` | 4 scripts | `fcn_MapGen_polytopesShrinkToGapSize` (corrected 2026-12-23: `ShrinkEvenly` takes the cut per edge, so it would double the gaps) |
| `fcn_MapGen_increasePolytopeVertexCount` | `fcn_MedialAxis_makeAdjacencyMatrixAndTriangleChains` and 1 script | `fcn_MapGen_polytopesIncreaseVertexCount` |
| `fcn_Laps_breakDataIntoLapIndices` | 4 test scripts | none: code left over from another repo's test |

- In all, 26 current files call at least one of them: 25 scripts and 1 function.
- **The map missed one more kind** (found by running, 2026-12-23): `fcn_geometry_findIntersectionOfSegments` still exists in GeomClass, but in a folder the installer does not put on the path. The straight planner calls it, so the modes `straight through` and `through or around` stop with an error. Step 0 checks for others like it.
- Of the 21 matching tests in the four `To…` folders, 8 are among them: the tests of `Astar`, `Astar3d`, `generateCostGraph`, `straightPlanner`, `countObstaclesInPath`, `polytopePointGapLocation`, `polytopeCalculateDualPerimeters` and `linePolytopeIntersections`.
- The medial-axis planner has no tests, and its first step calls a missing name.
- The suite's baseline (W003): no section that checks a result passes, and the setup function's route goes straight through obstacles.

## 4. The move table

New names are proposals; the sibling repos' own naming decides (Q014). "Callers" counts current code only; the map names every one. "Old name" is the deprecated function that current code still calls instead.

### 4.1 Bounded A\*: stay

| Function (`fcn_BoundedAStar_…`) | Test | Callers | Note |
|---|---|---|---|
| `AStarBounded` | yes | 1 function, 3 scripts | the planner |
| `AStarBoundedSetupForTiledPolytopes` | yes | 9 scripts | calls the deprecated `polytopePointsInPolytopes` |
| `calculateBoundingEllipsePolytope` | yes | 1 function, 2 scripts | |
| `calculateBoundingEllipseMinPerimPath` | yes | `AStarBounded`, 2 scripts | leave `ToStraightPlanner/` |
| `polytopeCalculateDualPerimeters` | yes, calls a missing name | `calculateBoundingEllipseMinPerimPath`, 1 script | the same |
| `polytopePointGapLocation` | yes, calls a missing name | setup, `polytopeCalculateDualPerimeters`, 1 script | the same |

### 4.2 A\*: to the AStar repo

| Function (`fcn_BoundedAStar_…`) | Proposed name | Test | Callers | Old name still called by |
|---|---|---|---|---|
| `Astar` | `fcn_AStar_planPath`: **done**, called inside | yes | 3 medial-axis functions, 14 scripts | `fcn_algorithm_Astar`: the app |
| `Astar3d` | `fcn_AStar_planPath`: **done**, called inside | yes | 10 scripts | none (since 2026-12-24, B015) |
| `generateCostGraph` | `fcn_AStar_generateCostGraph`: **done**, called inside | yes | 21 scripts | `fcn_algorithm_generate_cost_graph`: the app |
| `createPhantomGoal` | none: not needed anymore; retire with its callers | yes | 2 scripts | `fcn_algorithm_create_phantom_goal`: 1 script |
| `makePotentialFieldWeightMatrix` | none: retire, or keep here as an example | only for the old name | none | `fcn_make_potential_field_weight_matrix`: 1 script |

- The potential field is written into the code of the last one (a center at 2.2, 3), so it is an example more than a tool. AStar's agent also advises against moving it.
- `createPhantomGoal` goes wherever `generateCostGraph` goes, since it changes the cost graph and the heuristic together (AStar's advice).
- The name `fcn_AStar_planPath` is free: AStar renamed its old planner to `fcn_AStar_planPathAroundPolytopes`. (AStar's request W014, 2026-12-24)
- AStar has an installer, tests and a release now, AStar_2026_12_24. (the same request; not checked here)
- Three faults that AStar reported in `Astar` and `generateCostGraph` are repaired here (B018 to B020, 2026-12-24). AStar also designs a planner that stops only when a finish is the best open point; this one stops as soon as it sees a finish, so its route may not be the cheapest. (the same request)
- AStar's release AStar_2026_12_24b holds that planner. `fcn_AStar_planPath` replaces both `Astar` and `Astar3d` and takes several finishes, so `planPath3d` and `createPhantomGoal` are no longer needed there; `fcn_AStar_generateCostGraph` replaces the cost graph function. (AStar's request W006, 2026-12-24)
- **Done on 2026-12-24, on Sean's go (D012, W022):** the three old names call AStar's two functions inside, and give rows of points as before. They are not deprecated: they check the inputs, translate between point tables and point numbers, and draw the obstacles. The checks are in the work queue, Item notes, W021 and W022.

### 4.3 Visibility: to the VGraph repo

| Function | Proposed name | Test | Callers | Old name still called by |
|---|---|---|---|---|
| `fcn_BoundedAStar_checkReachability` | `fcn_VGraph_checkReachability` | yes | 3 medial-axis functions, 21 scripts | `fcn_check_reachability`: the app |
| `fcn_Visibility_linePolytopeIntersections` | `fcn_VGraph_linePolytopeIntersections` | yes, calls a missing name | `AStarBounded`, 3 scripts | none |
| `fcn_Visibility_3dGraphGlobal` | `fcn_VGraph_3dGraphGlobal` | yes | `3dGraphAddPoints`, 13 scripts | none (since 2026-12-24, B014) |
| `fcn_Visibility_3dGraphAddPoints` | `fcn_VGraph_3dGraphAddPoints` | yes | 1 script | none |

- **The two 3D functions cannot go first.** `3dGraphGlobal` calls `interpolatePolytopesInTime`, so moving it alone would make VGraph depend on BoundedAStar, which itself uses VGraph: a circle. That function needs a home below both first, or the two 3D functions go with section 4.5. Both also need the outside code `TriangleRayIntersection`, whose license and home must be settled. (VGraph's answer)
- **`linePolytopeIntersections` waits for VGraph's next release,** which corrects the values it takes as input. (VGraph's answer and its request W009)

### 4.4 Straight planner: no repo yet (Q015)

| Function (`fcn_BoundedAStar_…`) | Proposed name | Test | Callers | Old name still called by |
|---|---|---|---|---|
| `straightPlanner` | `fcn_Straight_planPath` | yes, calls a missing name | `AStarBounded`, 1 script | none directly |
| `polytopesNearLine` | see section 5 | yes | `AStarBounded`, `straightPlanner`, 1 script | none directly |
| `calculatePointToLineDistSquared` | see section 5 | yes | `polytopesNearLine`, 1 script | none directly |
| `countObstaclesInPath` | see section 5 | yes, calls missing names | 2 scripts | `fcn_general_calculation_count_obs_in_path`: 1 script |

### 4.5 Timespace (moving obstacles): no repo yet (Q015)

| Function (`fcn_BoundedAStar_…`) | Proposed name (`fcn_Timespace_…`) | Test | Callers | Old name still called by |
|---|---|---|---|---|
| `makeTimespacePolyhedrafromPolygons` | `makePolyhedraFromPolygons` | yes | 11 scripts | 3 scripts |
| `makeFacetsFromVerts` | `makeFacetsFromVerts` | yes | 11 scripts | 5 scripts |
| `makeTriangularSurfelsFromFacets` | `makeSurfelsFromFacets` | yes | 2 functions, 10 scripts | 6 scripts |
| `interpolatePolytopesInTime` | `interpolatePolytopesInTime` | yes | `3dGraphGlobal`, 9 scripts | 7 scripts |
| `interpolateRouteInTime` | `interpolateRouteInTime` | yes | 5 scripts | 8 scripts |
| `interpolateRouteSpatially` | `interpolateRouteSpatially` | yes | 1 script | 1 script |
| `animateTimespacePathPlan` | `animatePathPlan` | yes, but it writes a GIF file | 2 scripts | the older copy below |
| `fcn_animate_timespace_path_plan` (older copy) | retire | no | 7 scripts | |

### 4.6 Medial axis: no repo yet (Q015)

All 11 functions already carry the prefix `fcn_MedialAxis_`, so they keep their names. None has a test, and all are called only from their own folder.

| Function (`fcn_MedialAxis_…`) | Callers |
|---|---|
| `plannerWrapper`, `replanWrapper`, `generateAltRoutesFromNode` | 1 script each |
| `makeAdjacencyMatrixAndTriangleChains`, `addCostsToTriangleChains`, `pruneGraph` | `plannerWrapper`, 5 scripts each |
| `addPointToAdjacencyMatrixAndTriangleChains` | both wrappers, 4 scripts |
| `makeCostGraphAndAllPoints`, `processRoute` | both wrappers and `generateAltRoutesFromNode`, 4 scripts each |
| `removeDeadEnds`, `removeThroughNodes` | `pruneGraph` |

They depend on A\* (through `fcn_BoundedAStar_Astar`, since 2026-12-24) and on `checkReachability`.

### 4.7 The 56 deprecated functions

| Group | Count | Proposal |
|---|---|---|
| Called directly by current code | 17, since W024 only 5, by the app | the other 12 are in `Archive/`; the 5 follow when the app is changed |
| Reached only through those 17 | 1 | retire with them |
| Not reached by current code, in `Archive/` | 38 | retire, after Sean's review of each (Q017) |

The names in each group:
- **Called directly:** `fcn_BoundedAStar_greedyPlanner`, `fcn_BoundedAStar_polytopePointsInPolytopes`, `fcn_algorithm_Astar`, `fcn_algorithm_create_phantom_goal`, `fcn_algorithm_generate_cost_graph`, `fcn_algorithm_generate_dilation_robustness_matrix`, `fcn_check_reachability`, `fcn_general_calculation_count_obs_in_path`, `fcn_interpolate_polytopes_in_time`, `fcn_interpolate_route_in_time`, `fcn_interpolate_route_spatially`, `fcn_make_facets_from_verts`, `fcn_make_potential_field_weight_matrix`, `fcn_make_timespace_polyhedra_from_polygons`, `fcn_make_triangular_surfels_from_facets`, `fcn_plot_polytopes`, `fcn_visibility_clear_and_blocked_points_global`.
- **Reached only through those:** `fcn_visibility_clear_and_blocked_points`.
- **Not reached, in `Archive/` since 2026-12-24:** `fcn_algorithm_Astar3d`, `fcn_algorithm_bound_Astar`, `fcn_algorithm_setup_bound_Astar_for_tiled_polytopes`, `fcn_algorithm_straight_planner`, `fcn_bounding_ellipse_min_perimeter_path`, `fcn_bounding_ellipse_polytope_bounding_box`, `fcn_general_calculation_point_to_line_distances_squared`, `fcn_general_calculation_points_on_lines`, `fcn_polytope_calculation_dual_perimeters`, `fcn_polytope_calculation_point_gap_location`, `fcn_polytope_calculation_points_in_polytopes`, `fcn_polytope_calculation_polytopes_near_the_line`, `fcn_visibility_graph_3d_global`, `fcn_visibility_line_polytope_intersections`, `fcn_visibility_self_blocked_pts`.
- **Not reached, in `Archive/` since 2026-12-23:** `fcn_BoundedAStar_Astar3dOLD`, `fcn_BoundedAStar_AstarOLD`, `fcn_BoundedAStar_convertPolytopetoDedupedPoints`, `fcn_BoundedAStar_generateDilationRobustnessMatrix`, `fcn_BoundedAStar_loadTestMap`, `fcn_BoundedAStar_plotPolytopes`, `fcn_BoundedAStar_polytopeEditingShrinkEvenly`, `fcn_BoundedAStar_polytopesGenerateAllPtsTable`, `fcn_Map_Generation_map_name_to_map`, `fcn_algorithm_greedy_planner`, `fcn_convert_polytope_struct_to_deduped_points`, `fcn_find_edge_weights`, `fcn_general_calculation_euclidean_point_to_point_distance`, `fcn_polytope_calculation_centroid_and_area`, `fcn_polytope_editing_remove_edge_polytopes`, `fcn_polytope_editing_shrink_evenly`, `fcn_polytope_editing_shrink_to_average_max_radius_with_variance`, `fcn_polytope_generation_halton_voronoi_tiling`, `fcn_polytopes_generate_all_pts_table`, `fcn_util_load_test_map`, `fcn_visibility_graph_3d_add_points`, `fcn_visibility_graph_add_obstacle`, `fcn_visibility_graph_remove_obstacle`.

Two have already moved, by their own deprecation messages: the greedy planner to `fcn_Greedy_greedyPlanner` (the Greedy repo, not checked) and `polytopePointsInPolytopes` to `fcn_VGraph_polytopePointsInPolytopes` (found in the installed VGraph release).

### 4.8 Siblings that receive nothing

No function here was found that belongs to Dijkstra, HighSpeedSteadyState or BoundaryXP. The README mentions a high-speed path smoother, but as code in another repo; that code is now in HighSpeedSteadyState, under `fcn_HISSS_` names (its request W006, 2026-12-23).

### 4.9 What the siblings answered (W005)

Each answer is that repo's agent reading its own code; nothing was run.

| Repo | Answer | Effect on this plan |
|---|---|---|
| Dijkstra | Agrees that nothing here belongs there. It calls no function of BoundedAStar. Its `fcn_point_to_point_distances` also makes a cost matrix, but tests visibility too and has no heuristic; its `fcn_Dijkstra_paths` takes any cost matrix | none: no row changes. Its own two functions are not to be moved or renamed yet (open there with Sean) |
| AStar | Has none of the five and calls nothing of BoundedAStar. `Astar` and `Astar3d` fit; `generateCostGraph` probably, though its cost matrix is not particular to A\*; `createPhantomGoal` follows it; the potential field does not fit. No name clashes. Sean's answer on its role, as AStar reports it from the Kit: still developed, and the home for plain A\* functions from here | section 4.2 |
| VGraph | Has none of the seven and calls none. Fits: `checkReachability`, `linePolytopeIntersections`; the 3D pair by subject, but not yet. Does not fit: `countObstaclesInPath`, `polytopesNearLine`, `calculatePointToLineDistSquared`. No name clashes | sections 4.3 and 5; Q019 replaces Q016 |
| HighSpeedSteadyState | Nothing to receive, and no calls found. Provisional: the 24 functions its README describes are not in its repo | none for now |
| Greedy | Has `fcn_Greedy_greedyPlanner(cGraph, pointsWithData, (figNum))`, rewritten in November 2025, with other inputs (a cost graph, not a visibility graph) and a `route` of 2 columns, not 5. It also keeps an older copy with the call line of the one here. It calls nothing of BoundedAStar | step 1: a one-line wrapper would be wrong; changing the few callers and retiring the copy looks simpler. Compare both planners on the same maps first |

**`polytopePointsInPolytopes`:** the copy here and the one in VGraph's release do the same calculation with the same inputs and outputs (compared line by line, 2026-12-23, not run). VGraph suspects two faults in it, so they would be in both.

**AStar's planner cannot run from its own repo:** it calls four functions that are not there. All four have versions here or in VGraph with the same argument order; BoundedAStar answered this in its receipt for REQ_AStar_W001.

**The route through obstacles (section 3) is explained,** by a probe in the scratch copy on 2026-12-23: VGraph's release marks start and finish wrongly as blocked from each other, and BoundedAStar gives its planner a points table with two rows too many. Both parts are now repaired (B001 in the work queue) and give correct routes together; VGraph's part is not released yet.

**VGraph's open item W001 is settled** (its requests W009 and W014): `linePolytopeIntersections` no longer waits for it, only for VGraph's next release. In convex mode its inputs can still hold more than crossings.

## 5. Functions that two or more methods use

One home each, not copies. Until it is decided, five of them are together in `Functions/ToPlannerHelpers/` (Q019: "For now, please keep them in a folder while we make this decision").

**Claude's advice, as asked ("Please use judgement"):** no new repo for them yet. Only five functions are shared by nature, and four of those have a library that fits their subject, which every planner here installs already. A new repo would be one more release to wait for. What would change this advice: if AStar, Greedy or Dijkstra also need three or more of them, or if MapGen or GeomClass say no.

| Function | Used by | Proposed home |
|---|---|---|
| `checkReachability` | medial axis, A\* scripts, timespace scripts | VGraph: it works on the visibility graph alone |
| `linePolytopeIntersections` | bounded A\*, visibility tests | VGraph |
| `generateCostGraph` | A\*, timespace scripts | AStar |
| `Astar` | medial axis, A\* scripts | AStar |
| `straightPlanner` | bounded A\*, straight | the straight planner's home |
| `calculatePointToLineDistSquared` | bounded A\*, straight (through `polytopesNearLine`) | GeomClass: plain geometry, and it already holds the oldest version, `fcn_general_calculation_point_to_line_distances_squared` |
| `polytopesNearLine` | bounded A\*, straight | MapGen: it picks obstacles from a map (VGraph's advice). It calls the function above, so MapGen would have to use GeomClass; MapGen and GeomClass have not been asked |
| `countObstaclesInPath` | straight scripts; its test uses the greedy planner | stays here for now: it judges a finished path, which is planner work (VGraph's advice) |
| the timespace functions | the timespace scripts, and the tests of `Astar3d`, `createPhantomGoal` and `checkReachability` | the timespace home |

## 6. Methods with no repo yet: staged in this repo

Sean, 2026-12-23 (Q015): "Stage each into folders within this repo, and when ready, they will be moved into their own repo."

| Method | Folder | Holds | Still missing for a repo of its own |
|---|---|---|---|
| Straight planner | `Functions/ToStraightPlanner/` | 1 function, its test, 3 study scripts | a demo; the shared `polytopesNearLine` must have a home first |
| Medial axis | `Functions/ToMedialPlanner/` | 11 functions, a test for each (new, 2026-12-23), 7 scripts | a demo; `checkReachability` must have a home first; blocked corridors are kept in a global variable |
| Timespace | `Functions/ToVisibility3D/` | 7 functions, the three 3D visibility functions, 10 tests, 8 scripts | the animation test must be repaired (B024) and stop writing into the repo; the license of `TriangleRayIntersection` settled |

The bounded planner's three own helpers are back beside it in `Functions/`. `Astar3d` stays with the A\* functions, as AStar's agent agreed (section 4.9).

## 7. How each move is checked

The present suite cannot show that a move broke a caller (section 3), so each group gets its own checks, run in a scratch copy:
1. **Same answers.** Before the move, save the outputs of each function for a few fixed inputs. After it, the new function and the old-name wrapper must both give equal outputs (`isequaln`). This works even where the present answer is wrong: a move must not change it.
2. **Same callers.** Make the map again; only the expected lines may differ.
3. **One copy found.** `which -all` finds each name once. An old copy earlier on the path silently wins: VGraph's own `DEPRECATED` folder already holds two `fcn_BoundedAStar_` functions.
4. **No new failures** in the suite, against the W003 baseline.

**The wrapper:** the old file keeps its name and inputs, warns once that it is deprecated, and calls the new function. It goes when every receiving repo has reported Done and the map shows no caller.

**The library list** is in both demo scripts; each new repo must be added to both, or the wrapper fails on a fresh clone.

## 8. Plan

Small groups, in this order. Each starts only on Sean's go, and each receiving repo gets its own change request.

| Step | What moves | Needed before it moves |
|---|---|---|
| 0 | Nothing: repair the calls to missing names, and the planner's route through obstacles (Q018). This is BoundedAStar's own work, outside the Kit's request | the W003 baseline |
| 1 | A trial with functions that have already moved: `polytopePointsInPolytopes` (VGraph) and the greedy planner (Greedy) | saved outputs for both; for the greedy planner, Greedy's answer on its call line (the VGraph pair is compared and matches) |
| 2 | Shared functions: `checkReachability` first, then `calculatePointToLineDistSquared` and `polytopesNearLine`, then `linePolytopeIntersections` | Q019; saved outputs; the GeomClass and MapGen agents asked; for `linePolytopeIntersections`, VGraph's next release and a working test |
| 3 | **Done 2026-12-24, except the app.** A\*: `Astar`, `Astar3d`, `generateCostGraph`, `createPhantomGoal` | an installer and tests in AStar; saved outputs, including the 3D case; working tests for `Astar`, `Astar3d` and `generateCostGraph`; the app opened once by a person |
| 4 | Timespace: section 4.5, and the two 3D visibility functions | Q015; saved outputs; an animation test that writes only to a temporary folder |
| 5 | Medial axis: all 11 together | Q015; first tests ever: at least one end-to-end case through `plannerWrapper` and one through `replanWrapper` |
| 6 | Straight planner | Q015; a working `straightPlanner` test; `AStarBounded` in mode `straight through` checked before and after |
| 7 | Retire the deprecated functions that no longer have callers | Q017; a new map showing no caller, here and in the siblings |

Steps 4 to 6 do not depend on each other. Step 5 needs steps 2 and 3, because the medial axis calls `checkReachability` and A\*.

AStar and VGraph now have the kit and an agent of their own (both answered on 2026-12-23).

## Tests for the user

(none yet: nothing has been built)

## Open questions

### Question list

**Q051.** Where does the straight planner go? It is one function, `fcn_BoundedAStar_straightPlanner`, and the bounded planner calls it. Sean chose a repo of its own (Q045) before PlannerTools existed.
- (A) *Recommended.* PlannerTools. A repo for one function is one more release to keep up. The cost: PlannerTools needs no library today, and this function uses PathClass to find where a line crosses a wall. That part could be replaced by PlannerTools' own function for crossings (a guess, not tried).
- (B) A repo of its own, as decided.
- (C) It stays here for good, in `Functions/`, beside the planner that calls it.
- (Answered, Sean, 2026-12-26: A. The guess was right in part: plain MATLAB replaces PathClass, and a fault was found and repaired on the way, B027.)

**Q052.** What are the new repos for the medial axis (11 functions) and timespace (7 functions) called? Sean makes them on GitHub; the Kit then sets them up, as it did PlannerTools.
- (A) *Recommended.* `PathPlanning_GridFreePathPlanners_MedialAxis` and `PathPlanning_GridFreePathPlanners_Timespace`. The 11 functions already start with `fcn_MedialAxis_`, so they keep their names.
- (B) Only MedialAxis now. The timespace functions wait until VGraph has the 3D visibility functions.
- (C) Not now: both stay staged here.
- (Answered, Sean, 2026-12-26: A, "Both repos".)

**Q014.** May Claude read the sibling repos on this PC, read only: AStar, Dijkstra, Greedy, HighSpeedSteadyState, VGraph and BoundaryXP?
- (A) *Recommended.* Yes, all six; Sean gives the folder that holds them, or each path. Claude then checks every target, name and input in section 4, and finds calls from the siblings into this repo.
- (B) Only some; Sean names them.
- (C) No. Section 4 stays a proposal, and each receiving repo's agent checks its own part.
- (Answered, Sean, 2026-12-23: "Please contact Kit who is coordinating activity between each of the repos." The Kit chose the way of (C): requests sent the same night as W005.)

**Q015.** Where do the three methods without a repo go: straight planner, medial axis, timespace? (Replaces Q010.)
- (A) *Recommended.* They stay in BoundedAStar until the A\* and shared moves are done, then Sean decides. Fewer new repos at once, and the medial axis has no tests yet.
- (B) Each gets its own repo now.
- (C) Medial axis and timespace get repos; the straight planner stays, since bounded A\* calls it.
- (Answered, Sean, 2026-12-23: "Stage each into folders within this repo, and when ready, they will be moved into their own repo.")

**Q016.** Where do the functions that several methods share go (section 5)?
- (A) *Recommended.* Into repos that already exist and that the planners already install: VGraph for graph and obstacle questions, GeomClass for plain geometry.
- (B) Into one new shared repo for planner tools.
- (C) A copy in each method's repo. Simple at first, but the copies drift apart.
- (Withdrawn 2026-12-23, not answered: VGraph's answers changed option (A). Q019 replaces it.)

**Q019.** Where do the functions that several methods share go (section 5)?
- (A) *Recommended.* Into libraries the planners already install, each by its subject: `checkReachability` and `linePolytopeIntersections` to VGraph, `calculatePointToLineDistSquared` to GeomClass, `polytopesNearLine` to MapGen. `countObstaclesInPath` stays here.
- (B) Into one new shared repo for planner tools.
- (C) A copy in each method's repo. Simple at first, but the copies drift apart.
- (Answered, Sean, 2026-12-23: "Please use judgement. If it makes sense, the helper functions for all planners could go into their own repo. For now, please keep them in a folder while we make this decision." Claude's advice is in section 5.)

**Q017.** May the 23 deprecated functions that no current code reaches be retired (section 4.7)?
- (A) *Recommended.* Yes, as the last step, after the siblings are checked too. Git history keeps them.
- (B) Keep them.
- (Answered, Sean, 2026-12-23: "A, but each are reviewed by Sean at end. Suggest keeping them in an Archive folder during interim." They are in `Archive/` now.)

**Q018.** Should the calls to missing names and the route through obstacles be repaired before any move (step 0)?
- (A) *Recommended.* Yes. Tests that already fail cannot show that a move broke something.
- (B) No, move first; rely only on the saved-output comparison of section 7.
- (On hold, Sean, 2026-12-23: "Let's hold on this until setup of work is more clear across repos.")
- (Answered later the same night, Sean: yes, repair first; asked again as Q021, "A. Yes, B001 and step 0".)

## Change log

- 2026-12-22, Claude: first draft, from this repo's code and the six installed library releases. The sibling repos were not read.
- 2026-12-23 00:23, Claude: Q014 answered and Q018 on hold (Sean); each sibling's agent is asked to check its own rows (W005).
- 2026-12-23 00:42, Claude: section 4.9 added, with Dijkstra's answer.
- 2026-12-23 01:01, Claude: answers of AStar, VGraph and HighSpeedSteadyState added. Changed: the potential field no longer goes to AStar; `countObstaclesInPath` stays; `polytopesNearLine` is proposed for MapGen; the 3D visibility pair cannot go first; Q019 replaces Q016.
- 2026-12-23 02:59, Claude: the cause of the route through obstacles added (B001); VGraph's W001 is settled.
- 2026-12-23 03:20, Claude: B001 repaired; Q018 answered (repair first); one more broken call found.
- 2026-12-23 03:52, Claude: Greedy's answer added. Step 0 is under way (W009 in the work queue holds its state; section 3 describes the state before it).
- 2026-12-23 04:13, Claude: step 0 is done on its branch, except one script whose missing helper exists nowhere (W013). The replacement for `fcn_MapGen_polytopesShrinkFromEdges` is corrected in section 3.
- 2026-12-23 05:22, Claude: Q015, Q017 and Q019 answered (Sean). Sorted into staging folders and `Archive/`; sections 5 and 6 rewritten. The folder names and test counts in sections 2 and 4 describe the state before the sorting; the map file is up to date. VGraph's fix is released (VGraph_v2026_12_23), so step 2 no longer waits for it.
- 2026-12-24 03:21, Claude: the 3D demo and five scripts call `fcn_Visibility_3dGraphGlobal` now (B014); sections 4.3 and 4.7 and the map follow. The deprecated copy has no current caller left.
- 2026-12-24 14:18, Claude: six 3D scripts call `fcn_BoundedAStar_Astar3d` now (B015); sections 4.2 and 4.7 and the map follow. The deprecated `fcn_algorithm_Astar3d` has no current caller left.
- 2026-12-24 14:56, Claude: the last four scripts moved from the deprecated bounded planner to the current one; sections 4.1 and 4.7 and the map follow. 13 more deprecated functions have no current caller left.
- 2026-12-24 17:42, Claude: 15 unused deprecated functions moved to `Archive/` (Sean's go); section 4.7 and the map follow. Section 4.2 updated from AStar's request W014.
- 2026-12-24 20:37, Claude: section 4.2 updated from AStar's request W006 (its release with the replacements).
- 2026-12-24 22:42, Claude: step 3 done, except the app (W021, W022, Sean's go D012); sections 2, 4.2, 4.6, 6 and 8 and the map follow.

- 2026-12-25 02:53, Claude: Q045 to Q048 answered (Sean); "Review now" holds the approved plan. In section 8, step 2 now goes to PlannerTools.
- 2026-12-26 04:49, Claude: `ToAStar/` is empty (W029), and the 3D visibility functions no longer wait for the timespace ones (W030). "Review now" lists what is left in each folder; Q051 and Q052 added. The map is made again.
- 2026-12-26 05:06, Claude: Q051 and Q052 answered (Sean); requests sent to the Kit (W031) and to PlannerTools (W032).

## Sources

- The Kit's request REQ__Kit_W097.
- The generated map, `Documentation_BoundedAStar_functionMoves_map.md`.
- The W003 baseline, `Documents/Claude/work_queue.md`, Item notes.
- 2026-12-26, Claude: the five shared functions are in PlannerTools; "Review now" says so. Sections 2 to 8 were not rewritten.
- 2026-12-27, Claude: the medial axis is in MedialAxis (2026-12-26), the straight planner in PlannerTools, the 3D visibility functions in VGraph and the timespace functions in Timespace; "Review now" says so. The map is made again.
