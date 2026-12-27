# README_DATA.md
Last update:  2026-12-27 by S. Brennan (drafted with Claude)

## Description

Saved maps and test cases, in two folders. "Used by" comes from a search for each file's name in `Functions/` and `Studies/` (2026-12-27). "Added" is the date of the first commit, not the date the data was made. Nothing in the repo explains how these files were made; where that is not known, it says so.

### `Data/`

Holds this file. The demo menu keeps its marks here too, in `answersSoFar_BoundedAStar_demo.mat`, which git ignores: they are one person's. `DATA_testing_fcn_BoundedAStar_checkReachability.mat` (a visibility graph of 526 points) moved to `Archive/PlannerHelpers/` on 2026-12-26, with the test that used it.

### `Test_Fixtures/`

| File | Holds | Used by | Added |
|---|---|---|---|
| `shrunk_polytopes.mat` | 20 obstacles | `script_study_potential_field_hybrid` | 2023-10-10 |
| `shrunk_polytopes2.mat`, `tiled_polytopes1.mat`, `tiled_polytopes2.mat` | 20 obstacles each | nothing here | 2023-10-10 |
| `flood_plains/river_polytopes.mat` | 2175 obstacles; the source of the map is not known | nothing here | 2024-05-03 |

### Moved elsewhere

The folder `BoundedAStarData/` is gone since 2026-12-26: its Word document is in `Documents/`, its example figure in `Archive/UnusedData/`.

`AStarWorkspace.mat` (56.6 MB, a saved workspace of one planner run from 2025-08-21; nothing here uses it) was moved to `LargeData/` on 2026-12-25. It is not in the repo anymore, except in its history; Sean Brennan has it.

24 files that nothing here uses moved to `Archive/UnusedData/` on 2026-12-25, and `threadpulling_polytopes.mat` (20 moving obstacles) on 2026-12-27, when its study went to the Timespace library; `Archive/README.md` says what they are.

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
