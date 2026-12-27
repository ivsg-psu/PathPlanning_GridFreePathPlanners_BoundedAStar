# PathPlanning_GridFreePathPlanners_BoundedAStar
The repo for grid-free path planning using Bounded A-star algorithm, first started by Seth Tau (2019+), developed by Steve Harnett, and currently maintained by Dr. Brennan (sbrennan@psu.edu) and Kaelea Hayes (kaeleahayes@psu.edu).  This repo contains the bounded A* grid free path planner, variations of this path planner, and supporting infrastructure.  The visibility graph (vgraph) creation tools are in the VGraph library and the map tools in the MapGen library; the main demo, `script_demo_BoundedAStar`, installs both.


## Getting Started
### Installation

1. Use MATLAB R2025b, the release this code is tested on.
2. Clone the repo:

   ```sh
   git clone https://github.com/ivsg-psu/PathPlanning_GridFreePathPlanners_BoundedAStar
   ```

3. Run `script_demo_BoundedAStar` in the root folder. The first run downloads the libraries listed in `dependencies.json` from GitHub into a `Utilities` folder (about 380 MB), so it needs the internet once. It then puts everything on the MATLAB path and opens a menu of demos.
4. If no error appears and the menu opens, it works. Click a demo, or type its number:

| Demo | What it shows |
|---|---|
| 1 `script_demo_BoundedAStar_boundedSearch` | the shortest route through a field of obstacles, and how the search is limited to an ellipse |
| 2 `script_demo_BoundedAStar_plannerModes` | an obstacle that can be crossed at a cost, in each of the four planner modes |
| 3 `script_demo_BoundedAStar_movingWall` | getting past a moving wall, with time as the third axis |

Each demo has an explanation in `Documents/`, named `Documentation_BoundedAStar_DemoExplanation_<topic>.md`.

### Directories

- `Functions/` - the bounded A* planner and its helpers, and planning on a ready-made graph with the AStar library. Planning in space and time is described in `README3D.md`. `DEPRECATED/` holds old names that still work.
- `DemoScripts/` - the demos of the menu.
- `Studies/` - research scripts and the cost tuning app, listed in `Studies/README.md`.
- `Data/`, `Test_Fixtures/` - saved maps and test cases, described in `Data/README_DATA.md`.
- `Images/` - the images of the READMEs, listed in `Images/README_IMAGES.md`.
- `Documents/` - slides, notes and design documents.
- `Archive/` - old code that nothing here calls, not on the MATLAB path.
- `Installer/` - the IVSG installer function.
- `Utilities_gif/`, `Utilities_streamcolor/`, `Utilities_TriangleRayIntersection/` - outside code, each with its own `license.txt`.
- `Utilities/` - made by the first run; holds the installed libraries and is not part of the repo.

### Dependencies

The main script installs these, and the libraries they need in turn:

- [DebugTools](https://github.com/ivsg-psu/Errata_Tutorials_DebugTools) - input checks and the installer
- [MapGenClass](https://github.com/ivsg-psu/PathPlanning_MapTools_MapGenClassLibrary) - obstacle maps
- [PathClass](https://github.com/ivsg-psu/PathPlanning_PathTools_PathClassLibrary) - path tools
- [VGraph](https://github.com/ivsg-psu/PathPlanning_GridFreePathPlanners_VGraph) - visibility graphs, also with moving obstacles. Release VGraph_v2026_12_26 or newer: older ones lack the functions for moving obstacles, and before VGraph_v2026_12_23, routes can go through obstacles.
- [AStar](https://github.com/ivsg-psu/PathPlanning_GridFreePathPlanners_AStar) - the A* search. Release AStar_2026_12_24b or newer.
- [PlannerTools](https://github.com/ivsg-psu/PathPlanning_GridFreePathPlanners_PlannerTools) - small functions that several planners share, such as which obstacles are near a line, and the straight planner. Release PlannerTools_2026_12_27 or newer.
- [Timespace](https://github.com/ivsg-psu/PathPlanning_GridFreePathPlanners_Timespace) - moving obstacles as solid shapes in x, y and time, and animations of them
- [MedialAxis](https://github.com/ivsg-psu/PathPlanning_GridFreePathPlanners_MedialAxis) - the planner that stays in the middle of the corridors; the `script_study_voronoi_` studies use it (see `README_MEDIALAXIS.md`)


## General Architecture

- `fcn_BoundedAStar_planPath.m` – core planning algorithm
- `fcn_BoundedAStar_planPathOnGraph.m` and `fcn_BoundedAStar_planPathOnGraph3D.m` – plan on a map whose visibility graph is already known, in x and y, or in x, y and time.  The A* search in them is the AStar library's.  `fcn_BoundedAStar_generateCostGraph.m` makes the costs for them.
- `fcn_PlannerTools_planStraightPath.m` (PlannerTools library) – alternative planner that only plans a straight path without diverting around obstacles
- `fcn_BoundedAStar_planPathThroughPolytopes.m` – wraps and calls planning algorithms.  This is generally the entry point for calling the planner stack.  One purpose of this code is to find the search space boundary which will be explained later.
- `fcn_VGraph_clearAndBlockedPoints.m` (VGraph library) – creates the visibility graph for the polytope field from the given location.  An optional `isConcave` argument  allows for performing self-visibility checks between points on the same polytope which, for convex polytopes, were typically not checked.
- `fcn_VGraph_selfBlockedPoints.m` (VGraph library) – determines points blocked by the current obstacle (i.e. points that would be visible if the current obstacle was transparent)
- `fcn_VGraph_addObstacle` and `fcn_VGraph_removeObstacle` (VGraph library) - tools for adding and removing obstacles to a map without recalculating the entire visibility graph
- `fcn_VGraph_generateDilationRobustnessMatrix` (VGraph library) - a tool for estimating the corridor width, or robustness to obstacle dilation, around each vgraph edge
- `fcn_MapGen_loadTestMap` (MapGen library) - a simple utility for loading flood plain test fixtures with their associated starts and finishes
- `fcn_VGraph_polytopesGenerateAllPtsTable` (VGraph library) - this function contains a common dozen lines of boilerplate code block that was used in many places in this repo to generate a table of all possible points A* could visit from an input of polytopes, starts, and finishes.


## Key Features
### The Elliptical Boundary
Bounded A* is an algorithm which improves efficiency over A* by limiting the search space to paths navigable in less distance than the path that the Bug2 algorithm would plan.  This is visualized as a bounding ellipse below. For more on this, see § 3.2 of Seth Tau’s thesis: THE EFFECTS OF PATH-PLANNING UNCERTAINTY ONINTELLIGENT VEHICLE PERFORMANCE. This is the main planner that all subsequent planners are variations of.


![image](https://user-images.githubusercontent.com/67085752/200880560-4a5fa92d-a4f5-484c-951a-f77c3dec27f9.png)


The functions `fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath` and `fcn_BoundedAStar_calculateBoundingEllipsePolytope` perform this calculation.



### Starting in Obstacles
For the purposes of replanning the path after probing an obstacle (i.e. navigating into it to update the map's estimate of this obstacle's cost), the planner can be started in obstacles.  Note that the planner may backtrack out of high-cost obstcles to globally minimize path cost, rather than continuing straight through the obstacle.


![image](https://user-images.githubusercontent.com/67085752/200881599-922f0d10-b0fe-4d7f-84d1-e5e6a03c8197.png)


![image](https://user-images.githubusercontent.com/67085752/200881638-3bcec94f-3e0a-45c1-9543-50afc77c5c3d.png)

### Replanning

There are demonstrations for replanning from partially along an initial route which may be planned in order to mitigate replanning risk, e.g., the route may prioritize passing through wider corridors or visiting nodes with more departing edges such that replanning is more possible.
The main scripts demonstrating this behavior are:
- `script_study_polytope_canyon_replan` - this script plans two paths: (1) a distance reducing path and (2) a path that visits more connected nodes.  Then random edges are deleted from the vgraph and replanning is triggered from midway down the initial path.  The final paths are then compared to show that replanning from the more connected path is less costly and more likely to be successful.
- `script_study_polytope_canyon_replan_with_dilation` - This script is very similar to the above but it evaluates a corridor width cost function instead of a connectivity cost function.  This script plans two paths: (1) a distance reducing path and (2) a path that routes down edges with more free space around them.  Then obstacles are dilated to close off narrow corridors and replanning is triggered from midway down the initial path.  The final paths are then compared to show that replanning from the path that uses wider corridors is less costly and more likely to be successful.
- `script_study_polytope_canyon_corridor_width_incentive_weighting` - This script plans a series of paths using a distance reducing and corridor width incentivizing cost function with a range of different relative weightings on the cost function terms to show how this affects the resulting paths.
- `script_study_alternate_path_generation` - This script uses corridor width as a constraint rather than an objective and plans a series of paths, each with wider corridors to provide alternate routes if a route is too narrow to navigate.
- `script_study_animate_dilation_replan` - this script performs an example as in `script_study_polytope_canyon_replan_with_dilation` but uses the `gif` library to animate the path navigation, obstacle dilation, and path replanning.
- `script_study_voronoi_compare_vgraph_corridor_width` - demo script comparing corridor width as estimtated from vgraph to corridor width as estiamted from medial axis.  See Section 8.3 of Stephen Harnett's PhD dissertation for discussion of results.

## Planner Modes
The argument `planner_mode` for `fcn_BoundedAStar_planPath` and `fcn_BoundedAStar_planPathThroughPolytopes` can be used to modify the planner modality to one of the following:
- `legacy` only goes around obstacles


![image](https://user-images.githubusercontent.com/67085752/200879889-53d1bb8b-75f0-44f1-8981-a7213db9ef76.png)


- `through at vertices` allows the planner to go through or around each obstacle but only entering or exiting at vertices.  This is largely influenced by the `cost` field on the polytope struct which indicates the difficulty of traversing some distance through the obstacle as a portion greater than the difficulty of traversing free space (i.e. a polytope with a cost of 0.2 will be 20% more difficult to traverse so travelling 1 meter through this polytope is as costly as travelling 1.2 meters through free space).


![image](https://user-images.githubusercontent.com/67085752/200877936-cb150243-3f18-49a2-8755-52b2169d9a32.png)
![image](https://user-images.githubusercontent.com/67085752/200877955-7ea4e136-b3a1-48e0-ae65-a8cd21ac690a.png)


- `straight through` the planner only goes straight from the start to the goal, calculating the cost


![image](https://user-images.githubusercontent.com/67085752/200876748-f987bbf4-f197-4a76-879c-d3a60fede909.png)


- `through or around` allows the planner to go through all obstacles or around all


![image](https://user-images.githubusercontent.com/67085752/200880072-0354dd56-1f0a-415a-afc0-22bdd5975bb2.png)
![image](https://user-images.githubusercontent.com/67085752/200880027-b5f986d4-0c2b-436c-836d-2c4f9f303293.png)

## Cost Functions
There are numerous cost functions that can be used when planning.  To see how some of these behave, there is an interactive GUI here for tuning cost function terms and viewing the resulting paths: `Studies\app_gui_cost_function_tuning_front_end.mlapp`.
An outline of some of the cost functions and tools available for incentivizing different planner behaviors is below.  Note this is not an apples-to-apples list of different objective functions that can be interchanged with each other as some of these are fundamentally different planning paradigms. For example, the length cost matrix in row 1 and the visibility cost matrix in row 5 are both nxn matrices and can be linearly combined but the Pagan Path Planner in row 3 is a route post processer that operates in a fundamentally different manner.  The path angle penalty in row 4 is a cost placed on every pair of edges rather than a cost placed on each individual edge, like length cost, so while it can be used at the same time as length cost to reduce path length and path turns, they are not 1:1 cost functions that can be directly compared or interchanged.
| Problem   |      Goal      |  Cost Function/tool | Location |
|----------|---------|------|------|
| in a spatial or timespace map, long paths can be slow to navigate and costly in terms of fuel | penalize path length | path length cost | `Functions\fcn_BoundedAStar_generateCostGraph.m` |
| in a timespace map, high mission duration is undesirable | penalize expected path navigation time | path time cost | `Functions\fcn_BoundedAStar_generateCostGraph.m` |
| in a spatial map, speed at which the mission is executed should be increaed | modify a point to point path to navigate it at maximum speed | Pagan Path Planner for transforming linear path segments to high-speed curves | `fcn_HISSS_solveThreePointNObstacles` in `PathPlanning_GridFreePathPlanners_HighSpeedSteadyState` |
| turning can slow down vehicles and be energy expensive in the case of skid-steer vehicles | limit turns in the path | add a cost term for change in angle between path segments | alpha version of this functionality is here: `Functions\fcn_BoundedAStar_planPath.m`, in the "experimental curveyness penalty" section (switched off) |
| obstacles that are not mapped can block edges that were thought to be available at the time of planning thus making rerouting difficult |  want to methodically lower the cost of visiting nodes with more departing edges | visibility/rechability based cost function | Example of this is in use here: `Studies\script_study_polytope_canyon_replan.m` |
| mapped obstacles may have scale or position errors thus narrow spaces near obstacles may be cut off, making rereouring difficult | want to incentivize being in more open space | corridor width cost function will incentivize routing down wider corridors | cost matrix can be generated here: `fcn_VGraph_generateDilationRobustnessMatrix` (VGraph library), this is shown in use here: `Studies\script_study_polytope_canyon_replan_with_dilation.m` |
| obstacle fields may not be binary obstacle and free space maps, there may be zones with higher cost | need to represent cost scaling via polytopes that are traversable | cost function scaled by polytope cost | alpha version of this functionality is here: `Functions\fcn_BoundedAStar_planPath.m`, in the planner mode `through at vertices`; multiple layers of overlapping polytopes can also be flattened to have their costs combined: `PathPlanning_MapTools_MapGenClassLibrary\Functions\fcn_MapGen_polytopesFlattenMap.m` |

## Usage
Each function has a test script beside it, named `script_test_` and the function's name; its DEMO cases show how to call it. `help` and the function's name show the inputs and outputs. A figure number of -1 skips input checks and plots, for speed. The functions directly in `Functions/` take options by name, such as `FigNum=1`; the others take the figure number as their last input.

`script_test_all_functions`, run from the root folder after the main script, tests all functions in `Functions/` and its subfolders, except `DEPRECATED/`. It takes a few minutes.

## License
Distributed under the MIT License; see `LICENSE`. The three folders of outside code named above have their own licenses.

## Release notes
### BoundedAStar_2026_12_27
The planners share their code with the other path planning libraries now: the medial-axis planner, the straight planner and the functions for moving obstacles come from libraries that the main script installs.

**What's new**
- The functions for moving obstacles come from a library of their own, Timespace, under new names (table below). Inputs and their order are the same.
- The medial-axis planner comes from a library of its own, MedialAxis. Names and positional inputs are the same.
- The straight planner comes from the PlannerTools library, and the three functions for visibility with moving obstacles from the VGraph library.

**Fixed**
- With moving obstacles, on maps with small numbers (about 0.05 units wide or less, in the cases tested), edges and routes could go straight through an obstacle. VGraph's functions keep out of it. Routes from such maps made with earlier releases may be wrong.
- Seven faults of the medial-axis planner, most of them in replanning. Earlier routes from replanning more than once may be wrong.
- Random motions of obstacles no longer go up to 1.41 times farther than the limit.
- Points added to a route in x and y are no farther apart than asked for, and the start point is kept.
- Making an animation no longer closes other figures.

**Known issues**
- `fcn_BoundedAStar_planPathThroughPolytopes` gives no route when the start or the finish lies exactly on an obstacle's side or corner: it counts as inside, as before.
- The cost tuning app still calls old functions, in `Functions/DEPRECATED/`.

**What may break**
- Four studies are in the Timespace library now, under new names: `script_study_3d_polytope` is `script_study_Timespace_threePolytopes`, `..._multiple` is `script_study_Timespace_obstacleField`, `..._multiple_goal_sorting_heuristic` is `script_study_Timespace_goalSortingHeuristic`, and `..._multiple_threadpulling` is `script_study_Timespace_threadpulling`.
- `fcn_Timespace_animatePathPlan` does not ask before it replaces a GIF. It stops with an error if the file is there, unless `Overwrite=true`.
- 51 old functions are gone from `Archive/`. Nothing here called them; `Archive/README.md` names what replaced each.
- With the finish inside the blocked corridor, `fcn_MedialAxis_replanWrapper` now returns an empty route unless its option `FinishInBlockedCorridor` says otherwise.

- Eleven more old names work through this release, with a warning, as do the eleven of the release before. All of them go at the next release:

| Old name | New name |
|---|---|
| `fcn_BoundedAStar_straightPlanner` | `fcn_PlannerTools_planStraightPath` |
| `fcn_Visibility_3dGraphGlobal` | `fcn_VGraph_3dGraphGlobal` (other inputs: see its help) |
| `fcn_Visibility_3dGraphAddPoints` | `fcn_VGraph_3dGraphAddPoints` (other inputs: see its help) |
| `fcn_Visibility_3dEdgesThroughObstacles` | `fcn_VGraph_3dEdgesThroughObstacles` |
| `fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons` | `fcn_Timespace_makePolyhedraFromPolygons` |
| `fcn_BoundedAStar_makeFacetsFromVerts` | `fcn_Timespace_makeFacetsFromVerts` |
| `fcn_BoundedAStar_makeTriangularSurfelsFromFacets` | `fcn_Timespace_makeSurfelsFromFacets` |
| `fcn_BoundedAStar_interpolatePolytopesInTime` | `fcn_Timespace_interpolatePolytopesInTime` |
| `fcn_BoundedAStar_interpolateRouteInTime` | `fcn_Timespace_interpolateRouteInTime` |
| `fcn_BoundedAStar_interpolateRouteSpatially` | `fcn_Timespace_interpolateRouteSpatially` |
| `fcn_BoundedAStar_animateTimespacePathPlan` | `fcn_Timespace_animatePathPlan` |

- `fcn_Visibility_3dGraphAddPoints` without the obstacles is an error now. It gave a graph that was not safe, with a warning.
- The planner modes that go through obstacles stop with an error when an obstacle has no valid `cost`.

**How to update**
- Pull or download this release, then run `script_demo_BoundedAStar` once in every open MATLAB. It installs the libraries' newest releases and sets the paths. Until then the old copies can still be on the path and hide the library's.

### BoundedAStar_2026_12_26
The first release: planners that go from corner to corner around obstacles, without a grid.

**What's new**
- The A* functions use the AStar library inside. Where legs cost more than their length, or with several finishes, routes can change: they are the cheapest now.
- The main script opens a menu of three demos, which play step by step in one figure. Each has an explanation in `Documents/`.
- The research scripts are in `Studies/` and are named `script_study_`.
- The functions directly in `Functions/` take options by name, such as `FigNum=1`. Older calls work as before.
- Five functions that several planners share are in a library of their own, PlannerTools, which the main script installs. The planners get the same answers from them as before.

**Fixed**
- The bounded planner no longer returns routes straight through obstacles, and finds routes past long walls that it missed before.
- The 3D visibility functions no longer let an edge pass through a corner of an obstacle.
- Three corridor-width studies now give the cheapest routes. Their results differ from earlier ones.
- The study of alternate paths showed routes of its first mission in the plots of all later ones.
- The reachability check gave the number of points as its number of steps; it gives the fewest steps now.
- `script_study_polytope_canyon_replan` plans inside its map, with MapGenClass_v2026_12_25b or newer. Before, the start and finish points that MapGen gave it were far outside, so its earlier results should not be used.
- Asking for a figure no longer stops the planner when there is no route, or when the start is inside an obstacle.
- The straight planner no longer stops, or counts the side as inside, when a path runs along a slanted side of an obstacle.
- `fcn_BoundedAStar_calculateDualPerimeters` gave a wrong length for an obstacle whose list of corners does not end with the first one again.

**What may break**
- `fcn_BoundedAStar_createPhantomGoal` and `fcn_BoundedAStar_makePotentialFieldWeightMatrix` are in `Archive/` and not on the path anymore. Give all finishes to the planner at once instead of a phantom goal.
- Eleven functions have new names, five of them in PlannerTools. The old names still work for one release, with a warning:

| Old name | New name |
|---|---|
| `fcn_BoundedAStar_AStarBounded` | `fcn_BoundedAStar_planPath` |
| `fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes` | `fcn_BoundedAStar_planPathThroughPolytopes` |
| `fcn_BoundedAStar_Astar` | `fcn_BoundedAStar_planPathOnGraph` |
| `fcn_BoundedAStar_Astar3d` | `fcn_BoundedAStar_planPathOnGraph3D` |
| `fcn_BoundedAStar_polytopeCalculateDualPerimeters` | `fcn_BoundedAStar_calculateDualPerimeters` |
| `fcn_BoundedAStar_polytopePointGapLocation` | `fcn_BoundedAStar_findGapOfPoint` |
| `fcn_BoundedAStar_checkReachability` | `fcn_PlannerTools_checkReachability` |
| `fcn_BoundedAStar_calculatePointToLineDistSquared` | `fcn_PlannerTools_calculatePointToLineDistSquared` |
| `fcn_BoundedAStar_polytopesNearLine` | `fcn_PlannerTools_polytopesNearLine` |
| `fcn_BoundedAStar_countObstaclesInPath` | `fcn_PlannerTools_countObstaclesInPath` |
| `fcn_Visibility_linePolytopeIntersections` | `fcn_PlannerTools_linePolytopeIntersections` |

- Most functions whose names begin with `fcn_algorithm_`, `fcn_visibility_`, `fcn_interpolate_` or `fcn_make_` are in `Archive/` and not on the path anymore. `Archive/README.md` names the replacements.

**How to update**
- Pull or download this release, then run `script_demo_BoundedAStar` once. It installs the libraries' newest releases and sets the paths. Folders have moved, so do this in every open MATLAB.

The full history is in `Documents/Documentation_BoundedAStar_historyOfFirstRelease.md`.

## Contact
Sean Brennan (sbrennan@psu.edu). Project link: https://github.com/ivsg-psu/PathPlanning_GridFreePathPlanners_BoundedAStar
