# Three functions that are in the VGraph library now

They find which points can see each other when obstacles move, with time as the third axis. They came to [VGraph](https://github.com/ivsg-psu/PathPlanning_GridFreePathPlanners_VGraph) in its release VGraph_v2026_12_26 (Sean, Q045; W030). These are BoundedAStar's last copies, with their tests, off MATLAB's path since 2026-12-27.

| Copy here | Use this instead | What changed in the call |
|---|---|---|
| `fcn_Visibility_3dGraphGlobal` | `fcn_VGraph_3dGraphGlobal` | no `dt`; the figure number is `FigNum=` |
| `fcn_Visibility_3dGraphAddPoints` | `fcn_VGraph_3dGraphAddPoints` | the obstacles come before the new points and must be given; the figure number is `FigNum=` |
| `fcn_Visibility_3dEdgesThroughObstacles` | `fcn_VGraph_3dEdgesThroughObstacles` | nothing |

What the copies here still get wrong, as VGraph reports it: on maps with small numbers, edges through an obstacle are in the graph; an edge that leaves an obstacle through its first or last time can be called free; adding one single point, a map of one point, or an empty speed limit stops with an error.

The old names still work, with the inputs in the old order: short files in `Functions/DEPRECATED/` call the library. Without the obstacles, `fcn_Visibility_3dGraphAddPoints` is an error now; it gave a graph that was not safe.
