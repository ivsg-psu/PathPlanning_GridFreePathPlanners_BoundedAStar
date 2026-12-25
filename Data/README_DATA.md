# README_DATA.md
Last update:  2026-12-25 by S. Brennan (drafted with Claude)

## Description

Saved maps and test cases, in three folders. "Used by" comes from a search for each file's name in `Functions/` and `Studies/` (2026-12-25). "Added" is the date of the first commit, not the date the data was made. Nothing in the repo explains how these files were made; where that is not known, it says so.

### `Data/`

| File | Holds | Used by | Added |
|---|---|---|---|
| `DATA_testing_fcn_BoundedAStar_checkReachability.mat` | a visibility graph of 526 points, with the points, one start and five finishes | the test of `fcn_BoundedAStar_checkReachability` | 2025-11-07 |
| `DATA_fcn_VGraph_addObstacle_polytopeMapForTesting.mat`, `DATA_fcn_VGraph_removeObstacle_polytopeMapForTesting.mat` | 10 obstacles each | nothing here; the names say VGraph | 2025-11-07 |
| `DATA_fcn_Visibility_addObstacle_polytopeMapForTesting.mat`, `DATA_fcn_Visibility_removeObstacle_polytopeMapForTesting.mat` | 10 obstacles each | nothing here; the older names of the two above | 2025-11-03 |
| `DATA_testing_fcn_VGraph_findEdgeWeights.mat` | 5 obstacles, 24 points and a gap size | nothing here; the name says VGraph | 2025-11-07 |
| `matlab_workspace.mat` | a saved MATLAB workspace of 53 variables, about growing a region under wind (`allExpansions`, `cellArrayOfWindExitConditions`) | nothing here; origin not known | 2026-01-27 |

### `Test_Fixtures/`

| File | Holds | Used by | Added |
|---|---|---|---|
| `shrunk_polytopes.mat` | 20 obstacles | four timespace studies | 2023-10-10 |
| `threadpulling_polytopes.mat` | 20 moving obstacles | `script_study_3d_polytope_multiple_threadpulling` | 2023-12-07 |
| `shrunk_polytopes2.mat`, `tiled_polytopes1.mat`, `tiled_polytopes2.mat` | 20 obstacles each | nothing here | 2023-10-10 |
| `flood_plains/river_polytopes.mat` | 2175 obstacles; the source of the map is not known | nothing here | 2024-05-03 |

### `BoundedAStarData/`

| File | Holds | Used by | Added |
|---|---|---|---|
| `Polytope_Maps/map_idx_1` to `map_idx_9` (`.mat` and `.png`) | nine maps with starts and finishes, and a picture of each ("pre-generated maps") | nothing here | 2025-08-21 |
| `AStarExampleFigure.png`, `BoundedAStar Toolbox Dependencies.docx` | an example figure, and a document (not opened for this list) | nothing here | 2025-08-21 |

`AStarWorkspace.mat` (56.6 MB, a saved workspace of one planner run from 2025-08-21; nothing here uses it) was moved to `LargeData/` on 2026-12-25. It is not in the repo anymore, except in its history; Sean Brennan has it.

The wind maps and the test cases of BoundaryXP are in `Archive/BoundaryXP/`.

---

## Getting Started

* The main script `script_demo_BoundedAStar.m` puts `Data/` and `Test_Fixtures/` on MATLAB's path.
* Files over 20 MB do not go here but into `LargeData/`, which is not part of the repo.

### Dependencies

* None.

---
## Help

### Documentation

- `README.md` in the root folder.
