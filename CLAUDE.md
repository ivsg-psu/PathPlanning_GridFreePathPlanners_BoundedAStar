# BoundedAStar   (project code BASTR)
<!-- Kit v0.9 (DRAFT), roles per KIT-D029. Made from Claude_BrennanStarterKit profiles: core, matlab on 2026-12-20. Fill in every <...>; delete sections that don't apply. Keep under ~100 lines: this file loads in every session in this repo. -->

**Owner: Sean Brennan (sbrennan@psu.edu)**   <!-- The repo owner (KIT-D029): reviews and merges into main (in branch mode Claude makes its own claude/ branches, KIT-D053; in owner-commits mode the owner makes them), approves exceptions, deletions and copies between repos. Skills say "the repo owner" and mean this person. -->

**Session marker:  BoundedAStar**   <!-- One icon per project, from the list in the kit README; no two projects share one (KIT-D022). Every message starts with it, then the time. A second session on this project at the same time adds its role:  BoundedAStar·UI. -->

**This file and `Documents/Claude/` are this project's rules and record.** Nothing else holds project rules (no copies in a Claude app project, no stray how-we-work files). If another document disagrees with this one, say so to the user.

## Git
- **Git mode: branch mode**   <!-- "branch mode" (default: Claude commits and pushes only claude/… branches; the repo owner merges into main) or "owner commits" (opt-out: Claude never commits). The two modes differ in .claude/settings.json. To switch modes, the repo owner runs the kit's update_repo_kit.ps1 -GitMode branch (or owner): it changes this line and the settings together, keeping the repo's own rules. Details: skill git-workflow. -->
- File sizes: under 20 MB may be committed; over 20 MB goes to `LargeData/` (never committed) unless the repo owner approves an exception, recorded in `Documents/Claude/style_exceptions.md` (KIT-D030). (GitHub warns at 50 MB and refuses 100 MB.) `LargeData/` is backed up by the repo owner, by hand: no separate backup (Sean, Q006): it holds `AStarWorkspace.mat`, which commit f572f88 on GitHub still has, and outside course files (Q053), which commit dea1b3f still has. Ask again when something new goes in; Claude reminds them after major data changes and weekly.

## Purpose
*(Sources are in parentheses at the end of each line, here and below. "Read" means the code was read, not run. Drafted 2026-12-22.)*

- Grid-free path planning through polytope obstacle fields with bounded A\*: A\* whose search is limited to an ellipse around the start and goal. (README.md lines 2 and 20; `Functions/fcn_BoundedAStar_planPath.m` lines 270 and 295, read)
- It also holds plain A\* on a ready-made graph, in x and y or in x, y and time, and studies of the medial-axis planner and of moving obstacles, whose functions are in libraries of their own. (`Functions/`, `Studies/`; README_MEDIALAXIS.md; README3D.md)
- For the IVSG group at Penn State; the README names Sean Brennan and Kaelea Hayes as maintainers. (README.md line 2; the `ivsg-psu` GitHub addresses in the demo script)

## Start here
- State: `Documents/Claude/handoff.md`, `work_queue.md`, `decisions.md` (the kit's start-up hook, installed on each computer, shows Claude the top of the handoff and the open work at session start).
- Paths on this computer (where this repo is, Claude's work folder `Project_BoundedAStar`, git, MATLAB version): `CLAUDE.local.md`, one per computer, not committed. If it is missing, ask the user and create it from the kit's template.
- Design and reference docs: `Documents/Documentation_BoundedAStar_<topic>.md`.
- Using the Claude app instead of Claude Code: paste `Documents/Claude/claude_app_project_instructions.md` into the app project's instructions.

## Commands
Claude has run these only in scratch copies. Before any MATLAB run: skill `matlab-from-claude`.
- Demo: `script_demo_BoundedAStar`, from the repo root. It first installs the libraries (it may download them), sets the paths, then opens the demo menu. Under `-batch` the menu is skipped, unless `MATLABFLAG_BOUNDEDASTAR_DEMO_MENU_RESPONSES` holds answers, such as `1|2|3|q`. (run from a fresh copy, with its installer, 2026-12-27: 30 s, 380.1 MB of libraries)
- Full test suite: `script_test_all_functions`, from the repo root, after the demo has set the paths. It tests `Functions/` and its subfolders, except `DEPRECATED/`, prints a TOTAL line, and writes `script_test_fcn_BoundedAStar_all_stdout.txt`.
- Rebuild or batch command: none found. (file listing of the repo, 2026-12-22)

## Layout (only what differs from the profile's standard)
(Source for this section: file listing, 2026-12-22, unless a line says otherwise.)
- `Functions/`: the bounded A\* planner, its setup function and its bounding ellipse; the cost graph and two planners on a ready-made graph, which call the AStar library and stay here (Q045); the demo menu's three functions, copied from the template. With their tests.
- `DemoScripts/`: the demos of the main demo's menu, each with an explanation, `Documents/Documentation_BoundedAStar_DemoExplanation_<topic>.md`, and a picture in `Images/`. (W027)
- `Archive/`: the last copies of the five functions now in PlannerTools (`PlannerHelpers/`) and of the eleven now in MedialAxis (`MedialPlanner/`; same names as the library's, so never put it on the path), of the straight planner (`StraightPlanner/`, now in PlannerTools), of three 3D visibility functions (`Visibility3D/`, now in VGraph) and of seven timespace functions (`Timespace/`, now in the library of that name), old demos, BoundaryXP's files and unused data, off the path. Its README still names what replaced 51 old functions, which only the release BoundedAStar_2026_12_26 and git's history hold. (Sean, Q054; W033)
- `Functions/DEPRECATED/`: six old functions that only the cost tuning app calls, and 22 old names of current functions, which go to `Archive/` at the release after BoundedAStar_2026_12_27 (Sean, Q057); don't build on them. (its README)
- `Studies/`: 26 research scripts, `script_study_<topic>`, and the cost tuning app; not tests, not demos. (its README; exception in `Documents/Claude/style_exceptions.md`)
- `Test_Fixtures/`, `Data/`: saved maps and test cases. (`Data/README_DATA.md`)
- `Utilities/`: libraries the demo installs; git-ignored. (`.gitignore` line 39)
- `Utilities_gif/`, `Utilities_streamcolor/`, `Utilities_TriangleRayIntersection/`: outside code with its own licenses, kept in the repo. (the `license.txt` in each)

## Single sources ("one list in one place")
- Libraries to install: `dependencies.json` (direct ones only; each library brings its own).
- Planner modes (`legacy`, `through at vertices`, `through or around`, `straight through`): `Functions/fcn_BoundedAStar_planPath.m`, search for `planner_mode ==`. The README's four modes match the code. (read)   <!-- Other files point to the list instead of copying it (example: "what never goes to the student repo: README.md, 'What stays in this repo'"). -->

## Conventions for this repo
- Units and coordinates: no fixed unit. The planner uses whatever units the map has; km applies only where a plot or map says so. x is East, y is North. (Sean, 2026-12-23, Q003 C)
- Points tables have one row per point: `[x y point_id obs_id beg_end]`. (header of `Functions/fcn_BoundedAStar_calculateBoundingEllipsePolytope.m` line 60)
- Names use `AStar`, not `Astar`; older files still mix them. (`Documents/Documentation_BoundedAStar_historyOfFirstRelease.md`, 2025_11_04)
- A figure number of -1 skips input checks and plots, for speed. The functions directly in `Functions/` take options by name (`FigNum=`) and still by position; functions that will move get this form when they move. (Q050)
- Plots have solid lines only, no dotted or dashed ones. (Sean, 2026-12-26, L002; the medial-axis studies still have dashed lines)

## Related repos
- Change requests to any repo go to the shared folder `%USERPROFILE%\Desktop\Claude\Requests\<that repo>\`, never into that repo (skill `change-requests`, KIT-D052).   <!-- kit line: update_repo_kit.ps1 keeps it current -->
- `dependencies.json` names DebugTools, MapGen, PathClass, VGraph, AStar, PlannerTools, MedialAxis and Timespace; VGraph's and PlotRoad's own lists bring PlotRoad, GeomClass and GPSClass, and the clean install of 2026-12-27 also brought VSkel. Folders on each PC: `CLAUDE.local.md`, waiting on Sean (Q008).
- `PathPlanning_GridFreePathPlanners_AStar`: the A\* search and the cost graph; `fcn_BoundedAStar_planPathOnGraph`, `..._planPathOnGraph3D` and `..._generateCostGraph` call it. (`fcn_AStar_` calls in `Functions/`; W022)
- `PathPlanning_GridFreePathPlanners_PlannerTools`: six functions that several planners share, taken from this repo, among them the straight planner; the bounded planner calls three of them. Needs PlannerTools_2026_12_27 or newer. It needs no other library. (`fcn_PlannerTools_` calls; W026, W032)
- `PathPlanning_GridFreePathPlanners_MedialAxis`: the medial-axis planner, taken from this repo; only the `script_study_voronoi_` studies call it. (`fcn_MedialAxis_` calls; W031)
- `PathPlanning_GridFreePathPlanners_Timespace`: moving obstacles as shapes in x, y and time, routes over them and their animation, taken from this repo with four studies; the moving-wall demo and four studies here call it. (`fcn_Timespace_` calls; W031)
- `PathPlanning_GridFreePathPlanners_VGraph`: visibility graphs, since VGraph_v2026_12_26 also in x, y and time; the planner calls it directly. (`fcn_VGraph_` calls in `Functions/fcn_BoundedAStar_planPath.m` lines 244–312)
- `PathPlanning_MapTools_MapGenClassLibrary`: obstacle maps. (the same history, 2025_07_28 and 2025_11_06)
- `PathPlanning_PathTools_PathClassLibrary`: path tools, used by three replanning studies. (`fcn_Path_` calls)
- `PathPlanning_GeomTools_GeomClassLibrary` and `FieldDataCollection_VisualizingFieldData_PlotRoad`: installed only because other libraries need them; nothing here calls them. (search, 2026-12-24 and 2026-12-26)

## Glossary
- Polytope: a polygon obstacle on the map; its `cost` says how much harder it is to cross than free space. (README.md line 58)
- Visibility graph (vgraph): the points that can see each other, and the edges between them. (README.md line 10)
- Bounding ellipse: the limit on the search, from the length of a path known to exist. (README.md line 20)
- Dilation: growing the obstacles, to test how a path holds up when corridors narrow. (README.md lines 13 and 44)
- Medial axis: the Voronoi diagram's edges, used as a graph of corridors. (README_MEDIALAXIS.md lines 8 and 15)
- Timespace: x, y and time as three axes, for moving obstacles. (README3D.md; `Documents/steve_harnett_carry_over.md`, chapter 6)
- Phantom goal: one added point joined to every real goal at zero cost, so many goals become one. Not needed since 2026-12-24; its function is in `Archive/AStarExtras/`. (README3D.md)

## Gotchas
(Found by reading, 2026-12-22; none tested by running.)
- Loading maps 1 to 6 needs MapGenClass_v2026_12_24 or newer; older releases find them only from MapGen's own folder. The `cost` of maps 2 to 6 is random at every call. Up to that release, the starts and finishes of maps 4 and 5 and the first pair of map 6 were outside their maps; MapGenClass_v2026_12_25b repairs it, so results of `script_study_polytope_canyon_replan` (map 5) from before 2026-12-26 are wrong. (run, 2026-12-26; W014, W026)
- The medial-axis planner keeps its graph and the list of blocked corridors in global variables; a new plan clears the list since MedialAxis_2026_12_26, and only one map can be used at a time. With the finish in the blocked corridor, a replan gives an empty route unless `FinishInBlockedCorridor` says otherwise. (read, 2026-12-26; W031)
- BoundaryXP lives in its own repo (Sean, D009); what was left of it here is in `Archive/BoundaryXP/`. (Q039)
- The test suite silently skips a test whose name does not match its function exactly, capitals included. (`Functions/script_test_all_functions.m` line 381; it happened, W003)
- B001: correct planner routes need VGraph_v2026_12_23 or newer; with older releases, routes go straight through obstacles. (tested 2026-12-23)
- `fcn_BoundedAStar_planPathOnGraph` and `..._planPathOnGraph3D` give the cheapest route only if the heuristic is never above the real cost still to go: when `cgraph` is scaled, scale `hvec` too. (B021, run 2026-12-24)
- The points table given to the planner must not hold the start and finish rows (obstacle ID -1). (header of `Functions/fcn_BoundedAStar_planPath.m` line 20; B001)
- Running things changes tracked files (D005): the installer overwrites its own copy in `Installer/`; the test suite adds its log to `script_test_fcn_BoundedAStar_all_stdout.txt`; `script_study_animate_dilation_replan` and `script_study_polytope_canyon_replan_with_dilation` save figures and folders into the current folder; three timespace studies save a GIF there if their `flag_do_animation` is on, and replace an older one. Search a script for such calls before running it. (`Installer/fcn_DebugTools_autoInstallRepos.m` line 430; `Functions/script_test_all_functions.m` line 32; each script, read)
- Four functions got new names on 2026-12-25 and two on 2026-12-26, five moved to PlannerTools on 2026-12-26, and eleven to PlannerTools, VGraph and Timespace on 2026-12-27; short files with the old names stay in `Functions/DEPRECATED/` through the release BoundedAStar_2026_12_27, then go to `Archive/`. (Q035, Q036, Q057, W026, W030 to W032)
