# Seven functions that are in the Timespace library now

They make moving obstacles into solid shapes in x, y and time, and add points to routes. They have a library of their own, [Timespace](https://github.com/ivsg-psu/PathPlanning_GridFreePathPlanners_Timespace), since its release Timespace_2026_12_27 (Sean, Q045 and Q052; W031). These are BoundedAStar's last copies, with their tests and a sample GIF, off MATLAB's path since 2026-12-27.

| Copy here (`fcn_BoundedAStar_…`) | Use this instead (`fcn_Timespace_…`) | What the copy here gets wrong, as Timespace reports it |
|---|---|---|
| `makeTimespacePolyhedrafromPolygons` | `makePolyhedraFromPolygons` | an obstacle can move up to 1.41 times the limit, so obstacles can collide |
| `makeFacetsFromVerts` | `makeFacetsFromVerts` | with the corners in another order of rows, the outline can cross itself |
| `makeTriangularSurfelsFromFacets` | `makeSurfelsFromFacets` | stops for a wall of two corners |
| `interpolatePolytopesInTime` | `interpolatePolytopesInTime` | |
| `interpolateRouteInTime` | `interpolateRouteInTime` | the last point is lost when `dt` does not divide the last stretch; a route in two places at one time is put at its first point |
| `interpolateRouteSpatially` | `interpolateRouteSpatially` | gaps are wider than asked for, the start can be lost, and a closed route does not close |
| `animateTimespacePathPlan` | `animatePathPlan` | closes every open figure; stops at route times that are not times of the obstacles |

The inputs and their order are the same. **Different on purpose:** `animatePathPlan` does not ask before it replaces a GIF. It stops with an error if the file is there, unless `Overwrite=true`.

The old names still work: short files in `Functions/DEPRECATED/` call the library.

Four studies went to Timespace too (Sean, Q055): `Studies/README.md` gives their new names. They are not kept here; the release BoundedAStar_2026_12_26 and git's history have them.
