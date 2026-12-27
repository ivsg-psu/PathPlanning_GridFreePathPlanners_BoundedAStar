# The medial-axis planner is in the MedialAxis library now

It has a repo of its own, [MedialAxis](https://github.com/ivsg-psu/PathPlanning_GridFreePathPlanners_MedialAxis) (Sean, Q045 and Q052; W031). These are BoundedAStar's last copies of its 11 functions, with their tests, off MATLAB's path since 2026-12-26.

**Do not put this folder on the path.** The functions have the same names here and in the library, so the copy that comes first on the path runs, without any warning. For the same reason there are no short files that pass old calls on, as other moved functions have: a call by the same name finds the library.

What the copies here still get wrong, as MedialAxis reports it (release MedialAxis_2026_12_26 has the repairs):

| Function | What the copy here gets wrong |
|---|---|
| `fcn_MedialAxis_plannerWrapper` | a new plan keeps the corridors that were blocked on the last map |
| `fcn_MedialAxis_replanWrapper` | a second replan can stop although a way exists, or drive through a corridor already reported blocked; it can take the wrong end of the corridor for the way ahead; a later route can drive a blocked corridor from its other end; with the finish in the blocked corridor, the route goes through the blockage |
| `fcn_MedialAxis_makeAdjacencyMatrixAndTriangleChains` | stops when the first corridor explored has two junctions side by side |
| `fcn_MedialAxis_pruneGraph` | removes the whole graph on maps with one or two obstacles |

**Different on purpose:** with the finish in the blocked corridor, the library's `fcn_MedialAxis_replanWrapper` gives an empty route unless the option `FinishInBlockedCorridor` says otherwise.
