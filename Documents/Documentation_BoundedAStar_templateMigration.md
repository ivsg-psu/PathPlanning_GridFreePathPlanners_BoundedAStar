# Design: making BoundedAStar consistent with the IVSG template

**Status:** all 7 steps of section 6 are done (D015, D016), and since 2026-12-26 also the demos and the functions that stay here (D019). Sections 2 to 4 describe the repo before step 1.

## Review now

Compared again with the Templates repo on 2026-12-26: its release is still v1.10.

**Done on 2026-12-26** (W027 to W029): the demo menu and three demos with explanations (the main demo had none); the nine functions that stay in `Functions/` follow function template v1.2; `script_test_all_functions` tests the subfolders too (D19); the last two names that did not start with a verb (`Astar`, `Astar3d`); `Functions/ToAStar/`, `BoundedAStarData/` and `Figures/` are gone.

**What still differs:**

| # | Difference | Where | Why it is left |
|---|---|---|---|
| R1 | Old form of options and input checks; the medial-axis functions have no switches for checks (D13, D14, D16) | the 22 functions in the three `To…` folders | they get the new form in the repo they move to (Q050) |
| R2 | Names without this repo's name, or not verb first (D5) | the same | the same (Q040) |
| R3 | No template version line in the older tests (D12), and some tests have no fast-mode cases | 31 test scripts | low value; each is brought up when its function changes |
| R4 | Variable names with underscores (D15) | nearly all functions | the template asks it of new code only |
| R5 | Six old functions on the path, for the tuning app (D10) | `Functions/DEPRECATED/` | the app can be changed only in App Designer, by a person |
| R6 | **Done 2026-12-26:** another university's course files, among them a zip of 24 MB (the limit is 20 MB), are out of the repo | `LargeData/` on Sean's PC | the repo's history still has them (Q053) |

## 1. What it is for

Sean, 2026-12-24 23:12: "It looks like the names are not following the standard template style. Can Claude compare the code in BoundedAStar to the standard template and identify what code changes are needed to make this repo consistent?"

**Compared with:** the Templates repo on GitHub (its README and main demo, read 2026-12-24: release v1.10, function template v1.2, test script v1.2, main demo v1.9, bootstrap v1.8) and the kit's skill `matlab-ivsg-style`, which says how strong each rule is. MUST means required; SHOULD means preferred.

**Looked at:** 113 code files: 39 functions, 38 function tests, 36 other scripts. Left out, because old code is allowed to stay as it is: `Archive/`, `Functions/DEPRECATED/`, `Functions/OLD_code/`, and the outside code in `Utilities_…`. The counts come from a script that reads the files (`Project_BoundedAStar\scratch\claudeRun_w024Scan.m`); nothing was run. Two Templates documents, on demo scripts and on dependencies, were not read.

**The short answer:** Sean is right about the names, but they are the smaller part. The repo has never been moved to the template: it has the 2025 demo script, and no file carries a template line.

## 2. The differences, by weight

| # | Difference | Where | Rule |
|---|---|---|---|
| D1 | The main demo has the 2025 installer code, not the bootstrap; no template release line | `script_demo_BoundedAStar.m` | MUST 6 |
| D2 | No `dependencies.json`; the library list is in the demo | root folder | bootstrap v1.3 |
| D3 | 20 functions read **MapGen's** check and debug switches (`MATLABFLAG_MAPGEN_…`), so this repo's own switches do nothing there | 20 of the 26 functions that have switches | MUST 4 |
| D4 | A file of 56.6 MB is committed: `BoundedAStarData/AStarWorkspace.mat` (2025-08-21). No text or code file here names it, and no exception is recorded | data folder | MUST 10 |
| D5 | Function names: 16 without the repo's name, 9 more against the naming style, mostly not verb first (section 3) | 25 of 39 functions | MUST 1 |
| D6 | Three functions have no test under their own name | `makePotentialFieldWeightMatrix`, `addPointToAdjacencyMatrixAndTriangleChains` (the test's name is cut short), `fcn_animate_timespace_path_plan` | MUST 2 |
| D7 | `set(gca, …)` or `set(gcf, …)` | 14 functions, 18 calls | MUST 11 |
| D8 | The header's first lines do not name the file exactly | 5 functions; one names another function | MUST 1 |
| D9 | Internal helpers named otherwise, such as `INTERNAL_fcn_…` and `fcn_create_perimeter_paths`, instead of `fcn_INTERNAL_…` | 11 functions, and most 3D scripts | MUST 1 |
| D10 | Old code is on the path, since `Functions/` is added with its subfolders | `Functions/DEPRECATED/`, `Functions/OLD_code/` | MUST 7 |
| D11 | 33 research scripts among the functions; many are called `script_test_…`, although they test no function (section 4) | `Functions/` | MUST 1, template v1.4 |
| D12 | No template version line | all 113 files | SHOULD 3 |
| D13 | Optional inputs by position (`varargin`, `fig_num`) instead of `FigNum=` | 29 functions; only `fcn_Visibility_3dEdgesThroughObstacles` has the new form | SHOULD 1 |
| D14 | Input checks through DebugTools instead of MATLAB's own functions | 12 functions, 28 calls | when a file is changed anyway |
| D15 | Variable names with underscores | all 39 functions | SHOULD 2 |
| D16 | Header parts missing: EXAMPLES in 8, DEPENDENCIES in 4, FORMAT in 2. The 11 medial-axis functions have no switches for checks and debugging at all | see the scan | MUST 3 |
| D17 | Leftovers of the Laps library in tests, mostly commented out | 11 tests | clean-up |
| D18 | Two demos and four READMEs in the root folder; the README lacks installation, directories, dependencies and release notes; no `README_DATA.md` or `README_IMAGES.md` | root, `Data/`, `Images/` | template README |
| D19 | `script_test_all_functions` tests only 6 of the 39 functions. The template uses the release check of DebugTools instead | `Functions/` | template v1.4 |

**Already right:** a revision history in every function; the test sections (demo, test, fast, bug, fail) in nearly every test; `.gitignore`; the license; no code zips; one level of topic folders.

**D3 matters most for daily use:** the main demo switches this repo's input checks on or off, and 20 functions do not listen. If someone switches MapGen's checks off, they go off here too.

## 3. Names

**The rule:** `fcn_BoundedAStar_<verbNoun>`, no underscores inside, capitals as in `AStar`.

### 3.1 Names to change now

| Now | Proposed (Claude's draft) | What is wrong | Files that call it |
|---|---|---|---|
| `fcn_BoundedAStar_AStarBounded` | `fcn_BoundedAStar_planPath` | not verb first | 4 |
| `fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes` | `fcn_BoundedAStar_planPathThroughPolytopes` | the same | 9 |
| `fcn_BoundedAStar_Astar` | `fcn_BoundedAStar_planPathOnGraph` | the same, and `Astar` | 17 |
| `fcn_BoundedAStar_Astar3d` | `fcn_BoundedAStar_planPathOnGraph3D` | the same | 10 |
| `fcn_BoundedAStar_polytopeCalculateDualPerimeters` | `fcn_BoundedAStar_calculateDualPerimeters` | not verb first | 2 |
| `fcn_BoundedAStar_polytopePointGapLocation` | `fcn_BoundedAStar_findGapOfPoint` | the same | 3 |
| `fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons` | `fcn_BoundedAStar_makeTimespacePolyhedraFromPolygons` | small letter in `from` | 11 |
| `fcn_BoundedAStar_straightPlanner` | `fcn_BoundedAStar_planStraightPath` | not verb first | 2 |
| `fcn_BoundedAStar_polytopesNearLine` | `fcn_BoundedAStar_findPolytopesNearLine` | the same | 3 |

Each test script is renamed with its function. The folder `ToAstar/` becomes `ToAStar/`.

- **Who is affected:** callers in this repo, the tuning app (`Astar`'s old copy only), the READMEs and the move plan. In the libraries that the demo installs, no call of these planners was found. Other repos on Sean's PC were not searched.
- **The old names:** a short file with the old name could stay for one release, warn, and call the new one. It is needed only if students or papers use the old names.

### 3.2 Names to leave for now

| Names | Count | Why |
|---|---|---|
| `fcn_MedialAxis_…` | 11 | this will be right in the repo of their own that Sean plans (D009) |
| `fcn_Visibility_…` | 4 | they go to VGraph, whose prefix is `fcn_VGraph_`; `3dGraphGlobal` then also needs a verb |
| `fcn_animate_timespace_path_plan` | 1 | an older copy of `fcn_BoundedAStar_animateTimespacePathPlan`; the better change is to move its 7 callers and retire it |

Renaming the first two groups now would mean renaming them twice. They break a MUST rule, so they need a recorded exception, which only Sean can approve.

### 3.3 Names inside functions

Variables and inputs (`all_pts`, `fig_num`, `vgraph`) are in the old style in every function. The rule asks for new code only, and a sweep would touch nearly every line without changing what the code does. **Advice: no sweep;** change them when a function is rewritten anyway.

## 4. The research scripts

33 scripts in `Functions/` are neither function tests nor the test runner. Two are the demos that the main demo runs; the others are studies, such as `script_test_polytope_canyon` or `script_planning_performed_at_multiple_costs`.

- The name `script_test_…` says "test", but only two of them check anything (`script_test_3d_rectangle` and `script_test_3d_polytope_multiple`, three assertions together), and the template keeps that name for function tests.
- They are not demos in the template's sense either: that asks for one window that plays step by step, prints nothing, and has an explanation file. Rewriting 31 studies that way is not worth it.
- Some belong elsewhere: the main demo's TO-DO list, by Sean (2025-11-01), sends five of them to the MECC2025 scripts, and the medial-axis and timespace ones go with their planners.

**Advice:** move them, unchanged, out of `Functions/` into one folder, `Studies/`, and drop `test` from their names (`script_study_<topic>`). The template has no such folder, so this too needs a recorded exception. Sean chose this (D014).

## 5. What would show this plan is wrong

1. **Its weakest point is the renaming.** It touches the most files for no change in behavior, and papers, Steve Harnett's dissertation and students' code may name the old functions. If such uses are known, the old names should stay as short relay files.
2. **If the planners move to their own repos soon,** most of section 3.1 would be done twice: `Astar`, `Astar3d` and the straight and timespace functions are staged to leave. Then only the six functions directly in `Functions/` should be renamed now (four of the nine names).
3. **The new bootstrap changes how libraries are installed.** It must be tried from a fresh copy before anything else is built on it.

## 6. Plan

Each step is one commit or more on a branch, with all function tests before and after. The times are Claude's work.

| Step | What | Differences | Risk | Estimate |
|---|---|---|---|---|
| 1, **done** | Main demo to the current bootstrap, `dependencies.json`, library list checked (no call of PlotRoad was found here) | D1, D2, D12 for the demo | medium: installing changes; checked from a fresh copy | 30 min |
| 2, **done** | Repair the switches; name each file rightly in its header; plotting calls that name their axes; internal helper names | D3, D7, D8, D9 | low | 30 min |
| 3, **done** | Old code off the path; missing test and test name; Laps leftovers out | D6, D10, D17 | low; the 17 old functions that scripts still call must be replaced first, or stay on the path | 45 min |
| 4, **done** | Rename the four functions that Sean chose (D014), with tests, callers and READMEs; `ToAstar/` to `ToAStar/` | D5 | medium: many files | 30 min |
| 5, **done** | Research scripts to their own folder | D11 | low | 20 min |
| 6, **done** | README sections, `README_DATA.md`, `README_IMAGES.md`, one demo in the root folder | D18, D19 | low; the second demo waits for the BoundaryXP list (W002) | 30 min |
| 7, **done** | The large file: remove, move to `LargeData/`, or record an exception. Removing it does not shrink the repo's history | D4 | Sean decides | 5 min |
| Later | `FigNum=` options that also accept the old form; input checks without DebugTools; missing header parts | D13, D14, D16 | medium; its own work item, as the kit's rules say | not estimated |

**What steps 1 to 3 left open:**
- D10: six old functions stay on the path, because the tuning app calls them and can only be changed in App Designer (`Functions/DEPRECATED/README.md`).
- D6: the test of `fcn_BoundedAStar_animateTimespacePathPlan` had the right name but could not run; repaired on 2026-12-25 (B024).
- D7: research scripts still use `gca` and `gcf`; the rule is for functions.
- Seen, not in the table: `Functions/ToAstar/16-350 Planning Techniques for Robotics/` holds course files from outside. They are committed, and the folder is on the path.

Steps 1 to 3 make the code behave as the template expects. Steps 4 and 5 make the names consistent.

## Tests for the user

(none yet: nothing has been built)

## Open questions

### Question list

**Q053.** What should happen to the course files in `Archive/OutsideMaterial/`? They are from another university's planning course: a web page, three PDFs and a zip of 24 MB. Nothing here uses them, and the repo is public. Whether they may be passed on was not checked.
- (A) *Recommended.* Take them out of the repo, into `LargeData/` on Sean's PC. The repo's history on GitHub still has them.
- (B) Take out only the zip.
- (C) Keep them, with a recorded exception for the size.
- (Answered, Sean, 2026-12-26: A. Done.)

## Change log

- 2026-12-24 23:20, Claude: first version, from the scan and the template's release v1.10.
- 2026-12-24 23:23, Sean (D014):
  - **Q032,** which names should be changed: (A), the four functions directly in `Functions/` that break the rule, and the folder `ToAstar/`. Not chosen: (B) all nine names of section 3.1; (C) no names yet.
  - **Q033,** what should happen to the 31 research scripts: (A), move them unchanged to `Studies/`, named `script_study_<topic>`. Not chosen: (B) leave them until each planner moves; (C) Sean marks them first.

- 2026-12-25 00:10, Claude: steps 1 to 3 done on Sean's go (D015): commits 4e048e4, 2332fd2 and ddaec22. What was checked is in the work queue, Item notes, W024.

- 2026-12-25 01:35, Claude: steps 4 to 6 done on Sean's go (D016, Q034 to Q042). The names are the drafts of section 3.1; of the other five names there, none changed. D19 stays open: the suite still tests only the functions directly in `Functions/`.

- 2026-12-25 01:41, Claude: step 7 done: the file is in `LargeData/` on Sean's PC (Q038).

- 2026-12-26 04:49, Claude: compared again, on Sean's go (D019). "Review now" says what was done and what still differs; Q053 added.

## Sources

- Templates repo, `README.md` and `script_demo_Templates.m` on `main`: https://github.com/ivsg-psu/Errata_MATLAB_Templates (read through a helper agent, 2026-12-24)
- The kit's skills `matlab-ivsg-style` and `repo-migration`
- `AStar_2026_12_24c`, a repo already on the template, as a worked example
- `Documentation_BoundedAStar_functionMoves.md`, for where each function goes
