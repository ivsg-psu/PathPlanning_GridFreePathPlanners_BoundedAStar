# PathPlanning_GridFreePathPlanners_BoundedAStar
The repo for grid-free path planning using Bounded A-star algorithm, first started by Seth Tau (2019+), developed by Steve Harnett, and currently maintained by Dr. Brennan (sbrennan@psu.edu) and Kaelea Hayes (kaeleahayes@psu.edu).  This repo contains the bounded A* grid free path planner, variations of this path planner, and supporting infrastructure.  The visibility graph (vgraph) creation tools are in the VGraph library and the map tools in the MapGen library; the main demo, `script_demo_BoundedAStar`, installs both.


## General Architecture

- `fcn_BoundedAStar_AStarBounded.m` – core planning algorithm
- `fcn_BoundedAStar_straightPlanner.m` – alternative planner that only plans a straight path without diverting around obstacles
- `fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes.m` – wraps and calls planning algorithms.  This is generally the entry point for calling the planner stack.  One purpose of this code is to find the search space boundary which will be explained later.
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
- `script_test_polytope_canyon_replan` - this script plans two paths: (1) a distance reducing path and (2) a path that visits more connected nodes.  Then random edges are deleted from the vgraph and replanning is triggered from midway down the initial path.  The final paths are then compared to show that replanning from the more connected path is less costly and more likely to be successful.
- `script_test_polytope_canyon_replan_with_dilation` - This script is very similar to the above but it evaluates a corridor width cost function instead of a connectivity cost function.  This script plans two paths: (1) a distance reducing path and (2) a path that routes down edges with more free space around them.  Then obstacles are dilated to close off narrow corridors and replanning is triggered from midway down the initial path.  The final paths are then compared to show that replanning from the path that uses wider corridors is less costly and more likely to be successful.
- `script_test_polytope_canyon_corridor_width_incentive_weighting` - This script plans a series of paths using a distance reducing and corridor width incentivizing cost function with a range of different relative weightings on the cost function terms to show how this affects the resulting paths.
- `script_test_alternate_path_generation` - This script uses corridor width as a constraint rather than an objective and plans a series of paths, each with wider corridors to provide alternate routes if a route is too narrow to navigate.
- `script_animate_dilation_replan` - this script performs an example as in `script_test_polytope_canyon_replan_with_dilation` but uses the `gif` library to animate the path navigation, obstacle dilation, and path replanning.
- `script_test_voronoi_compare_vgraph_corridor_width` - demo script comparing corridor width as estimtated from vgraph to corridor width as estiamted from medial axis.  See Section 8.3 of Stephen Harnett's PhD dissertation for discussion of results.

## Planner Modes
The argument `planner_mode` for `fcn_BoundedAStar_AStarBounded` and `fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes` can be used to modify the planner modality to one of the following:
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
There are numerous cost functions that can be used when planning.  To see how some of these behave, there is an interactive GUI here for tuning cost function terms and viewing the resulting paths: `Functions\ToAstar\app_gui_cost_function_tuning_front_end.mlapp`.
An outline of some of the cost functions and tools available for incentivizing different planner behaviors is below.  Note this is not an apples-to-apples list of different objective functions that can be interchanged with each other as some of these are fundamentally different planning paradigms. For example, the length cost matrix in row 1 and the visibility cost matrix in row 5 are both nxn matrices and can be linearly combined but the Pagan Path Planner in row 3 is a route post processer that operates in a fundamentally different manner.  The path angle penalty in row 4 is a cost placed on every pair of edges rather than a cost placed on each individual edge, like length cost, so while it can be used at the same time as length cost to reduce path length and path turns, they are not 1:1 cost functions that can be directly compared or interchanged.
| Problem   |      Goal      |  Cost Function/tool | Location |
|----------|---------|------|------|
| in a spatial or timespace map, long paths can be slow to navigate and costly in terms of fuel | penalize path length | path length cost | `Functions\ToAstar\fcn_BoundedAStar_generateCostGraph.m` |
| in a timespace map, high mission duration is undesirable | penalize expected path navigation time | path time cost | `Functions\ToAstar\fcn_BoundedAStar_generateCostGraph.m` |
| in a spatial map, speed at which the mission is executed should be increaed | modify a point to point path to navigate it at maximum speed | Pagan Path Planner for transforming linear path segments to high-speed curves | `fcn_HISSS_solveThreePointNObstacles` in `PathPlanning_GridFreePathPlanners_HighSpeedSteadyState` |
| turning can slow down vehicles and be energy expensive in the case of skid-steer vehicles | limit turns in the path | add a cost term for change in angle between path segments | alpha version of this functionality is here: `Functions\fcn_BoundedAStar_AStarBounded.m`, in the "experimental curveyness penalty" section (switched off) |
| obstacles that are not mapped can block edges that were thought to be available at the time of planning thus making rerouting difficult |  want to methodically lower the cost of visiting nodes with more departing edges | visibility/rechability based cost function | Example of this is in use here: `Functions\ToAstar\script_test_polytope_canyon_replan.m` |
| mapped obstacles may have scale or position errors thus narrow spaces near obstacles may be cut off, making rereouring difficult | want to incentivize being in more open space | corridor width cost function will incentivize routing down wider corridors | cost matrix can be generated here: `fcn_VGraph_generateDilationRobustnessMatrix` (VGraph library), this is shown in use here: `Functions\ToAstar\script_test_polytope_canyon_replan_with_dilation.m` |
| obstacle fields may not be binary obstacle and free space maps, there may be zones with higher cost | need to represent cost scaling via polytopes that are traversable | cost function scaled by polytope cost | alpha version of this functionality is here: `Functions\fcn_BoundedAStar_AStarBounded.m`, in the planner mode `through at vertices`; multiple layers of overlapping polytopes can also be flattened to have their costs combined: `PathPlanning_MapTools_MapGenClassLibrary\Functions\fcn_MapGen_polytopesFlattenMap.m` |
