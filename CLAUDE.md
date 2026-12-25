# BoundedAStar   (project code BASTR)
<!-- Kit v0.9 (DRAFT), roles per KIT-D029. Made from Claude_BrennanStarterKit profiles: core, matlab on 2026-12-20. Fill in every <...>; delete sections that don't apply. Keep under ~100 lines: this file loads in every session in this repo. -->

**Owner: Sean Brennan (sbrennan@psu.edu)**   <!-- The repo owner (KIT-D029): reviews and merges into main (in branch mode Claude makes its own claude/ branches, KIT-D053; in owner-commits mode the owner makes them), approves exceptions, deletions and copies between repos. Skills say "the repo owner" and mean this person. -->

**Session marker: 🌟 BoundedAStar**   <!-- One icon per project, from the list in the kit README; no two projects share one (KIT-D022). Every message starts with it, then the time. A second session on this project at the same time adds its role: 🌟 BoundedAStar·UI. -->

**This file and `Documents/Claude/` are this project's rules and record.** Nothing else holds project rules (no copies in a Claude app project, no stray how-we-work files). If another document disagrees with this one, say so to the user.

## Git
- **Git mode: branch mode**   <!-- "branch mode" (default: Claude commits and pushes only claude/… branches; the repo owner merges into main) or "owner commits" (opt-out: Claude never commits). The two modes differ in .claude/settings.json. To switch modes, the repo owner runs the kit's update_repo_kit.ps1 -GitMode branch (or owner): it changes this line and the settings together, keeping the repo's own rules. Details: skill git-workflow. -->
- File sizes: under 20 MB may be committed; over 20 MB goes to `LargeData/` (never committed) unless the repo owner approves an exception, recorded in `Documents/Claude/style_exceptions.md` (KIT-D030). (GitHub warns at 50 MB and refuses 100 MB.) `LargeData/` is backed up by the repo owner, by hand: place waiting on Sean (Q006; no `LargeData/` folder exists yet); Claude reminds them after major data changes and weekly.

## Purpose
*(Sources are in parentheses at the end of each line, here and below. "Read" means the code was read, not run. Drafted 2026-12-22.)*

- Grid-free path planning through polytope obstacle fields with bounded A\*: A\* whose search is limited to an ellipse around the start and goal. (README.md lines 2 and 20; `Functions/fcn_BoundedAStar_AStarBounded.m` lines 270 and 295, read)
- It also holds variations: plain A\*, a straight planner, a medial-axis planner, and planning in x, y and time around moving obstacles. (folders under `Functions/`; README_MEDIALAXIS.md; README3D.md)
- For the IVSG group at Penn State; the README names Sean Brennan and Kaelea Hayes as maintainers. (README.md line 2; the `ivsg-psu` GitHub addresses in the demo script)

## Start here
- State: `Documents/Claude/handoff.md`, `work_queue.md`, `decisions.md` (the kit's start-up hook, installed on each computer, shows Claude the top of the handoff and the open work at session start).
- Paths on this computer (where this repo is, Claude's work folder `Project_BoundedAStar`, git, MATLAB version): `CLAUDE.local.md`, one per computer, not committed. If it is missing, ask the user and create it from the kit's template.
- Design and reference docs: `Documents/Documentation_BoundedAStar_<topic>.md`.
- Using the Claude app instead of Claude Code: paste `Documents/Claude/claude_app_project_instructions.md` into the app project's instructions.

## Commands
Claude has run these only in scratch copies. Before any MATLAB run: skill `matlab-from-claude`.
- Demo: `script_demo_BoundedAStar`, from the repo root. It first installs the libraries (it may download them), sets the paths, then runs the 2D and 3D A\* demos. (run from a fresh copy, with its installer, 2026-12-24: 64 s, 310.8 MB of libraries)
- Full test suite: `script_test_all_functions`, from the repo root, after the demo has set the paths. It tests only the files directly in `Functions/`, not its subfolders, and writes `script_test_fcn_BoundedAStar_all_stdout.txt`. (`Functions/script_test_all_functions.m` lines 31–32 and 134, read)
- Rebuild or batch command: none found. (file listing of the repo, 2026-12-22)

## Layout (only what differs from the profile's standard)
(Source for this section: file listing, 2026-12-22, unless a line says otherwise.)
- `Functions/`: the bounded A\* planner, its setup function and its bounding ellipse, with their tests.
- `Functions/ToAstar/`, `ToStraightPlanner/`, `ToMedialPlanner/`, `ToVisibility3D/` (timespace): the other planners, each staged in its folder until it moves to a repo of its own. (Sean, 2026-12-23, D009)
- `Functions/ToPlannerHelpers/`: functions that several planners share; where they go is not decided. (D009)
- `Archive/`: 38 old functions that no current code calls, off the path, until Sean has reviewed each one. Nothing in it is deleted before that. (D009)
- `Functions/DEPRECATED/`, `Functions/OLD_code/`: old versions; don't build on them. (deprecation notes in `script_demo_BoundedAStar.m`, revision history)
- `Test_Fixtures/`, `Data/`, `BoundedAStarData/`: saved maps, wind fields and test cases.
- `Utilities/`: libraries the demo installs; git-ignored. (`.gitignore` line 39)
- `Utilities_gif/`, `Utilities_streamcolor/`, `Utilities_TriangleRayIntersection/`: outside code with its own licenses, kept in the repo. (the `license.txt` in each)

## Single sources ("one list in one place")
- Libraries to install: `script_demo_BoundedAStar.m` lines 755–780, no EDIT HERE block. `script_demo_BoundaryXp.m` lines 86–107 holds a second copy of the list. (both read)
- Planner modes (`legacy`, `through at vertices`, `through or around`, `straight through`): `Functions/fcn_BoundedAStar_AStarBounded.m` lines 187, 310, 370 and 445. The README's four modes match the code. (read)   <!-- Other files point to the list instead of copying it (example: "what never goes to the student repo: README.md, 'What stays in this repo'"). -->

## Conventions for this repo
- Units and coordinates: no fixed unit. The planner uses whatever units the map has; km applies only where a plot or map says so. x is East, y is North. (Sean, 2026-12-23, Q003 C)
- Points tables have one row per point: `[x y point_id obs_id beg_end]`. (header of `Functions/fcn_BoundedAStar_calculateBoundingEllipsePolytope.m` line 60)
- Names use `AStar`, not `Astar`; older files still mix them. (`script_demo_BoundedAStar.m` line 558)
- A figure number of -1 as the last input skips input checks and plots, for speed. (header of `Functions/fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes.m` lines 34–38)

## Related repos
- Change requests to any repo go to the shared folder `%USERPROFILE%\Desktop\Claude\Requests\<that repo>\`, never into that repo (skill `change-requests`, KIT-D052).   <!-- kit line: update_repo_kit.ps1 keeps it current -->
- The demo installs the six repos below, plus DebugTools, which its installer always adds. (`script_demo_BoundedAStar.m` lines 755–780) Folders on each PC: `CLAUDE.local.md`, waiting on Sean (Q008).
- `PathPlanning_GridFreePathPlanners_AStar`: the A\* search and the cost graph; `fcn_BoundedAStar_Astar`, `..._Astar3d` and `..._generateCostGraph` call it. (`fcn_AStar_` calls in `Functions/ToAstar/`; W022)
- `PathPlanning_GridFreePathPlanners_VGraph`: visibility graphs; the planner calls it directly. (`fcn_VGraph_` calls in `Functions/fcn_BoundedAStar_AStarBounded.m` lines 244–312)
- `PathPlanning_MapTools_MapGenClassLibrary`: obstacle maps. (demo script revision history, 2025_07_28 and 2025_11_06)
- `PathPlanning_PathTools_PathClassLibrary`: path tools, used by the replanning scripts. (`fcn_Path_` calls in `Functions/ToAstar/`)
- `PathPlanning_GeomTools_GeomClassLibrary`: segment intersections, used by the straight planner. (`Functions/ToStraightPlanner/fcn_BoundedAStar_straightPlanner.m` line 184)
- `FieldDataCollection_VisualizingFieldData_PlotRoad`: installed, but no `fcn_PlotRoad_` call was found in this repo's `.m` files. (search, 2026-12-22)

## Glossary
- Polytope: a polygon obstacle on the map; its `cost` says how much harder it is to cross than free space. (README.md line 58)
- Visibility graph (vgraph): the points that can see each other, and the edges between them. (README.md line 10)
- Bounding ellipse: the limit on the search, from the length of a path known to exist. (README.md line 20)
- Dilation: growing the obstacles, to test how a path holds up when corridors narrow. (README.md lines 13 and 44)
- Medial axis: the Voronoi diagram's edges, used as a graph of corridors. (README_MEDIALAXIS.md lines 8 and 15)
- Timespace: x, y and time as three axes, for moving obstacles. (README3D.md; `Documents/steve_harnett_carry_over.md`, chapter 6)
- Phantom goal: one added point joined to every real goal at zero cost, so many goals become one. Not needed by `fcn_BoundedAStar_Astar3d` since 2026-12-24. (README3D.md lines 171–175)

## Gotchas
(Found by reading, 2026-12-22; none tested by running.)
- MapGen's `fcn_MapGen_loadTestMap` finds maps 1 to 6 only when the current folder is MapGen's own; the scripts here change folder around the call. (run, 2026-12-23; W014)
- The medial-axis planner keeps its graph and the list of blocked corridors in global variables; clear `denylist_route_chain_ids` before planning on another map. (read, 2026-12-23)
- W002: the BoundaryXP functions now live in their own repo (Sean, D009). They were removed here in commit 0240cdc, but its demo and README remain, and `script_demo_BoundaryXp.m` still lists the removed folder `Functions_CostCalculation`. (`git show --stat`; file listing)
- The test suite silently skips a test whose name does not match its function exactly, capitals included. (`Functions/script_test_all_functions.m` line 381; it happened, W003)
- B001: correct planner routes need VGraph_v2026_12_23 or newer; with older releases, routes go straight through obstacles. (tested 2026-12-23)
- `fcn_BoundedAStar_Astar` and `..._Astar3d` give the cheapest route only if the heuristic is never above the real cost still to go: when `cgraph` is scaled, scale `hvec` too. (B021, run 2026-12-24)
- The points table given to the planner must not hold the start and finish rows (obstacle ID -1). (header of `Functions/fcn_BoundedAStar_AStarBounded.m` line 20; B001)
- Running things changes tracked files (D005): the installer overwrites its own copy in `Installer/`; the test suite adds its log to `script_test_fcn_BoundedAStar_all_stdout.txt`; `script_animate_dilation_replan` and `script_test_polytope_canyon_replan_with_dilation` save figures and folders into the current folder; the timespace animation can replace a `timespace_animation.gif`. Search a script for such calls before running it. (`Installer/fcn_DebugTools_autoInstallRepos.m` line 430; `Functions/script_test_all_functions.m` line 32; each script, read)
- W003: the test suite's "1 m-file in root folder" check should fail: there are two demo scripts. (same file, line 61)
