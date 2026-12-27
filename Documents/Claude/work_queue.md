# Work queue: BoundedAStar   (updated 2026-12-27)
Next IDs: Q059 · S001 · W036 · D028 · T002 · B029 · L003 · R001
<!-- Kit v0.9. The kit's startup hook shows Claude this file from the top down to the Item notes, Finished or Done section, each line cut at about 260 characters: keep the important parts near the top, and every card shown (the start-up text ends with "cut for length" when it is not; long sections go below Item notes). The priorities are cards: skill session-handoff and its cards.md (template, fields, rules; Kit W084). Claude updates the ID ledger in the same edit that assigns an ID. -->

## Goals
*Two to five goals: what will be true, for whom, and what shows it is reached. Every card names one. Claude drafts them marked (draft); the user confirms.*
- **G1 A new group member can find, run and understand the current planners from the READMEs.** Done when: every function and file the READMEs name exists in this repo or in a repo they name, and the demo runs from a fresh clone.
- **G2 The current planner functions can be trusted, because their tests really run.** Done when: `script_test_all_functions` finds a matching test for every function directly in `Functions/`, and all of them pass.
- **G3 (draft) The repo holds only bounded A\* work and the planners Sean wants kept with it.** Done when: Sean has decided where each `Functions/To…` folder and the BoundaryXP leftovers belong, and they are there. Reached with the release BoundedAStar_2026_12_27.

## Names
*Names a cold reader (who knows the user's projects but not this session) would not know.*
- **BoundaryXP** (draft): wind and reachability functions, removed from this repo by Kaelea Hayes in commit 0240cdc (2026-06-23); they have their own repo now (Sean, D009).
- **VGraph** (draft): the separate repo that holds the visibility graph functions, since 2026-12-26 also those for moving obstacles.

## Priorities
*As of: 2026-12-27 02:21*
*One card per open W- or T-item, ranked in the user's order (#1 first). Status is Now, Waiting, Paused, Blocked or Someday; Next by is the user's first name, Claude, or a repo. Fields and rules: skill session-handoff, cards.md.*

### #1 The next release has no old names and no leftovers
*All functions that belong elsewhere are in their libraries. 22 short files keep the old names working, and a few small things in old code wait for a quiet hour.*
- **Status:** Waiting
- **Goal:** G1
- **What:** Take the 22 old names off the path, and clear the small leftovers.
- **Why:** The old names were promised for a limited time only, and hide which function is meant. Sean kept the first eleven for one more release, to give other repos time (Q057).
- **How:** Search first for code that still calls an old name; then move the files to Archive/ and say so in the release notes.
- **Then:** That release has something that may break, so its notes name every old name.
- **Next by:** Claude
- **Next:** Do W034 when a next release of this repo is planned
- **Waits on:** a reason for a next release
- **Sean's part:** Light: the go for that release
- **Duration:** Claude 1 hour, Sean 10 min
- **Can start:** when a next release is planned
- **As of:** 2026-12-27 02:21
- **W-items:**
  - W034 (Claude, waiting): the 22 old names in `Functions/DEPRECATED/` go to `Archive/`; Resumes when: a release after BoundedAStar_2026_12_27 is planned
  - W035 (Claude, waiting): small leftovers. A part of `fcn_BoundedAStar_planPathThroughPolytopes` is never reached (its TO-DO); 4 TODO marks in two planner functions, 16 in studies; dashed lines in older studies (L002); the tuning app calls six old functions, and only a person can change it, in App Designer. Resumes when: the same

## Waiting on the user
*Only what is still undecided or untested; answered items come off as soon as they are read. A BUG answer closes the test and the fix becomes a card.*
### Questions
*Self-contained: files, items, options (recommended first), what each leads to.*
- None.

### Reviews
- `Project_BoundedAStar\delete_ready.txt`: Claude's test copies from 2026-12-27. Sean runs the kit's clean-up script when it suits.

### Tests to run
*T-step ranges and the design file they are in.*
- None.

## Bugs (open)
*Full B-items are kept here until closed (skill debugging).*
- None. (B001 to B028 are closed; see Item notes.)

## Rules learned (to place into the kit)
*`L### (<who>, YYYY-MM-DD HH:MM) "<their words>" → proposed layer: global / skill / project`*
- L001 (Sean, 2026-12-24 14:00) "If it's a small number, say less than 5, let's wait to do a merge until later. Generally, Sean does a merge under one of 3 conditions. If there's a shutdown about to occur, if there's a release, or if there's more than roughly 10 commits." → proposed layer: global (skill git-workflow §1, "Merge or just commit?"). Until then it holds in this repo: Claude counts with `git log --oneline origin/main..HEAD` before asking for a merge, and keeps further work on the same branch.
- L002 (Sean, 2026-12-26 05:35) "Minor comment: avoid dotted lines please." → proposed layer: global (skill matlab-ivsg-style, and the demo rules of the Templates repo). Claude reads it as no dotted and no dashed lines in plots; it holds in this repo now (CLAUDE.md, Conventions).

## Item notes
*Longer records of cards, by ID, when a card would grow too long.*

### W031, second half, with B028: the timespace functions come from Timespace, 2026-12-27
Release Timespace_2026_12_27, answering REQ_Timespace_W003 and the Kit's REQ__Kit_W121. All seven functions were read before they were run.
- **Old and new on the same inputs, before anything was switched:** 76 calls in the function tests and studies. 62 the same. 14 differ, each as Timespace announced: 9 of `makeTimespacePolyhedrafromPolygons` (motions no longer longer than the limit), 5 of `interpolateRouteSpatially` (gaps no wider than asked for). (`scratch\claudeRun_w031tsSummary.m`)
- **After the switch:** 253 test sections pass, none fail. All 26 studies that stay run to their end (loops shortened, the 3D ones on 4 obstacles) and end as before, except two. `..._potential_field_hybrid`: other random motions, the same route. `..._animate_dilation_replan`: more points along the same routes, so more frames.
- **B028 On maps with small numbers, edges and routes with moving obstacles went through an obstacle.** Reported by the Kit and VGraph, confirmed here with a separate calculation (`scratch\claudeRun_w031tsSmall.m`). **Repro:** a moving box on a map shrunk from 100 to 0.05 units, time shrunk alike. **Expected:** no edge through it. **Actual, with the old code:** 372 of 3517 edges, and a leg of the route. Also for a moving wall on a map of 0.024 units. On maps of 0.098 units and more, none in these cases. **Fix:** VGraph's functions (W030). **Guard:** BUG case 90028 in the test of `planPathOnGraph3D`.
- **Corners picked by their number:** MapGen turns clockwise corner lists around since MapGenClass_v2026_12_25. In 2825 calls it turned 2106 of 9676 obstacles, all while a map was made, loaded or enlarged. By reading: the planner looks up corner numbers in the list it uses, and the studies that enlarge obstacles make their point tables afterwards. **Guard:** TEST case 20094 in the test of `planPathThroughPolytopes`: one box listed three ways, the same route.
- **Seen on the way:** a start or finish on an obstacle's side counts as inside, so there is no route. Old behavior, now in the function's header.
- **Clean install** into an empty folder: 30 s, 380.1 MB of libraries; the three demos of the menu and the test suite ran there. The release check (`fcn_DebugTools_testRepoForRelease`) passes; its warnings are in the merge request.
- **The 2025 entries** of the main demo's history are in `Documents/Documentation_BoundedAStar_historyOfFirstRelease.md`, word for word, since the release check asks for short summaries.
- **Not checked:** the plots by eye; the 3D studies at full size; the tuning app; code outside this repo that uses the old names.

### W030 and W032: the 3D visibility functions from VGraph, the straight planner from PlannerTools, 2026-12-27
Releases VGraph_v2026_12_26 and PlannerTools_2026_12_27. All four functions were read before they were run.
- **Old and new on the same inputs, before anything was switched:** 586 calls in the function tests, demos and studies (loops shortened, the 3D studies on 4 obstacles). 537 of the straight planner: the same, to 3e-14, one of them an error in both. 49 in 3D: 48 exactly the same; one is an error now, on purpose: `3dGraphAddPoints` without the obstacles. (`scratch\claudeRun_w030Studies.m`, `claudeRun_w030Tests.m`, summed up by `claudeRun_w030Summary.m`)
- **All 30 studies, from the old state to the new one:** everything each study ends with was compared, old code and libraries against new ones. Only timings, texts and rounding (below 1e-14) differ.
- **After the switch:** 329 test sections pass, none fail. The 52 sections of the four moved tests are in the archive; two of them expect what changed on purpose (an error's name, and the call without obstacles). The main demo runs, and `which -all` finds the libraries' functions.
- **What these calls do not show:** none of them meets the faults that the two libraries repaired (small numbers, overlapping obstacles, a cost of Inf); those rest on the libraries' own tests.
- **Old names:** four files in `Functions/DEPRECATED/`; those of the two graph functions take the inputs in the old order. New TEST case 20093 in the test of `planPathOnGraph3D`, and one more row in the one of `planPath`. The test of `animateTimespacePathPlan` still uses an old name: its folder waits for Timespace.
- **`TriangleRayIntersection`** is in VGraph too, with the same content. The copy here stays, since `script_study_3d_intersection_checking_multiple_facets` calls it.
- **Not checked:** the plots by eye; the 3D studies at full size; the tuning app; code outside this repo that uses the old names.

### W031, first half: the medial-axis planner comes from MedialAxis, 2026-12-26
Release MedialAxis_2026_12_26, answering its requests REQ_MedialAxis_W001, W005, W007 and W009. The planner's two wrappers were read before they were run, and all its functions were searched for commands that delete, download or run other code.
- **Old and new on the same inputs, before anything was switched:** 120 calls, 31 in the function tests and 89 in the studies; every output compared, with no tolerance. 118 are identical, two of them the same error. (`scratch\claudeRun_w031Compare.m`, notes in `scratch\w031_notes_*.txt`)
- **Different: the two replans of `script_study_voronoi_planning_interface`,** each by one point. Same corridors, same triangles, same narrowest width; the new route leaves out the center of the triangle just ahead of the vehicle, where the corridor is reported blocked. Lengths 5.7167 → 5.6982 and 7.0733 → 7.0438. The library's code does this on purpose; its release notes do not mention it. (`claudeRun_w031Interface.m`)
- **What these calls do not show:** none of them meets one of the seven faults that MedialAxis repaired; those rest on MedialAxis' own tests.
- **Finish in the blocked corridor:** only that study calls the replanner, and its finish is outside. It asks for `'go around'` now; the routes are the same with all three choices.
- **After the switch:** 380 test sections of this repo pass, none fail; the 99 sections of the 11 archived tests pass with the library; all seven medial-axis studies run to their end. From the main demo's own path, `which -all` finds one copy of each of the 11 functions, the library's, also when the libraries were installed before MedialAxis existed.
- **No old-name files:** the names are the same in the library, so a file here would hide it.
- **Not checked:** the plots by eye; the other studies, which call none of these functions, with the newer MapGen (v2026_12_26) and PathClass (v2026_12_26b) that the installer brings now; code outside this repo.

### B027: the straight planner beside slanted sides, 2026-12-26
Found about 05:01 while checking, for W032, whether `fcn_BoundedAStar_straightPlanner` can do without PathClass.
- **Repro:** a path that runs along a slanted side of a convex obstacle. **Expected:** no distance inside. **Actual:** on 2,150 random paths, one stopped with an error and one counted 64.4 inside. **Cause:** rounding: the crossings with a side parallel to the path were found at odd places.
- **Fix:** the path is cut where it meets a side, and the middle of each piece is tested, with a tolerance (as in B013). In plain MATLAB, without PathClass. It also handles a start or finish inside an obstacle, and U-shaped obstacles, which stopped before.
- **Checked:** the other 2,148 answers are the same as before, to 1e-13; a separate calculation agrees on all; as fast as before (0.08 ms). **Guard:** BUG case 90027 and TEST case 20003; both fail with the old code. All function tests: 479 sections pass, none fail. The nine studies that plan straight or basic maps run to their end. (`scratch\claudeRun_w031Clip.m`)

### W027 to W029, with B025 and B026: demos, function template, `ToAStar/`, 2026-12-26
- **B025 A figure number stopped the planner when there was no route.** `fcn_BoundedAStar_planPath`: no route found. `fcn_BoundedAStar_planPathThroughPolytopes`: the start or finish inside an obstacle. **Expected:** a plot of the map. **Actual:** errors "Index in position 1 exceeds array bounds" and "Unrecognized function or variable 'pointsWithData'". **Guard:** BUG cases 90025 in both tests; they fail with the old code.
- **B026 `fcn_BoundedAStar_calculateDualPerimeters` was wrong for open outlines,** those that do not repeat the first corner at the end. The planner always passes closed ones, so no route was affected. **Guard:** BUG case 90026; it fails with the old code.
- **Checked:** 34 test scripts, 477 sections pass, none fail, also in a fresh copy that installs the newest libraries. There the menu ran all three demos. All 27 studies that W026 names were run after the changes (loops shortened, 3D ones on 4 obstacles).
- **The phantom goal:** `script_study_3d_polytope_multiple` gives the same route without it, on 4 and 6 obstacles. A weak check: that route is a straight one. The stronger one is TEST case 20001 of `planPathOnGraph3D`: 300 random graphs with up to 3 finishes agree with MATLAB's own shortest path.
- **Not checked:** the tuning app in its new folder; the demo window by eye (T001).

### W026: the five shared functions come from PlannerTools, 2026-12-26
Release PlannerTools_2026_12_26. All of it was read before it was run.
- **Old and new on the same inputs,** at every call in the function tests and in 27 studies (loops shortened, the 3D ones on 4 obstacles), before anything was switched: every answer that the code here uses was the same, among them about 2,370 calls each of `polytopesNearLine` and `linePolytopeIntersections` by the planner. (`scratch\claudeRun_w026Part.m`, notes in `scratch\w026_notes_*.txt`)
- **Different, and right now:** the number of steps of `checkReachability`, which no code here uses; and its table of reachable points in 55 calls on large graphs. Two studies use that table, `..._polytope_canyon` and `..._canyon_replan`; for them it is the same. (`claudeRun_w026Canyon.m`)
- **After the switch:** 388 test sections pass, none fail, with the libraries of 2026-12-25 and again with the newest ones; the 60 sections of the five moved tests are in PlannerTools now. Demo and suite run from a fresh copy that installs PlannerTools. The same 27 studies run to their end, among them all 21 that changed.
- **Found on the way:** MapGenClass_v2026_12_25b moved the starts and finishes of maps 4 and 5 and the first pair of map 6 into their maps (its B014). Of the studies, only `..._canyon_replan` used wrong points. It no longer stops with shortened loops. (`claudeRun_w026Maps.m`)
- **Not checked:** the tuning app; code outside this repo that uses the old names.

### W024, steps 4 to 6, with B024: 2026-12-25
- **Step 4, commit 82a97de:** four functions renamed (Q035), folder `ToAStar/`. The old names warn once and call the new ones, for one release (Q036); each test checks that.
- **B024 The test of `fcn_BoundedAStar_animateTimespacePathPlan` never ran.** Found 2026-12-24 at about 23:55. It used variables that were not made; it was left out of every test run "because it writes a GIF", which hid that. **Fix, commit fbf08fc:** the test plans a route past a moving wall and counts the GIF's frames, in a temporary folder. The function asked about overwriting whenever a GIF of the same name was anywhere on MATLAB's path; it now looks only in the current folder.
- **Step 5, commit e0c656d:** 31 studies in `Studies/`; `Studies/README.md` holds old and new names.
- **Step 6, commit 98ad4d9:** README parts, `README_DATA.md`, `README_IMAGES.md`, three style exceptions, BoundaryXP's 27 files to `Archive/`.
- **Checked:** 441 test sections pass, none fail, with the old and the new MapGen release. Demo and suite run from a fresh copy, without a FAILED line. The tuning app was not opened.

### W024, steps 1 to 3, with B022 and B023: 2026-12-24
- **Step 1, commit 4e048e4:** main demo on bootstrap v1.8, `dependencies.json` with five direct libraries (PlotRoad and GeomClass are not called here; VGraph brings them). From a fresh copy the demo ran twice.
- **B022 The test suite stopped with recent DebugTools releases,** which no longer have `fcn_DebugTools_directoryStringQuery`. **Fix:** the suite searches the files itself. **Checked:** it runs to its end in a fresh copy.
- **B023 20 functions listened to MapGen's switches (`MATLABFLAG_MAPGEN_…`), not this repo's.** **Fix, commit 2332fd2:** `MATLABFLAG_BOUNDEDASTAR_…`. **Guard:** BUG case 90023 in the test of `generateCostGraph`, which fails with the old function.
- **Step 2, same commit:** headers, axes given to plot calls, helper names. 13 plots and the animation's frames are the same pixel by pixel.
- **Step 3, commit ddaec22:** 13 old functions, two old scripts and three old tests to `Archive/`; six old functions stay for the tuning app (`Functions/DEPRECATED/README.md`). Old and new gave the same results on the same inputs (`scratch\claudeRun_w024OldNew.m`), except two compared otherwise or not at all: see `Archive/README.md`.
- **Checked after step 3:** 426 test sections pass, none fail (without the animation test, B024). The demo and the suite run from a fresh copy. 12 of the 13 changed scripts that were run reach their end, the 3D ones on 4 obstacles; `script_test_linear_occupancy` stops in MapGen as before (W014).

### B021 and W023: closed 2026-12-24
- **B021 Three corridor-width scripts can miss the cheapest route.** Found 2026-12-24, while checking W022. **Repro:** `script_test_polytope_canyon_corridor_width_incentive_weighting`, first mission, first weight. **Expected:** cost 5.82 (MATLAB's own shortest path). **Actual:** 10.33, with the old planner and the new one. **Cause:** the cost graph is multiplied by the weight `w`, the heuristic is not, so it is above the real cost still to go, and A\* may then stop too early. **Fix:** `hvec = w*hvec;`, in all three scripts (Sean, Q031 A). **Checked:** all 90 routes that the three scripts plan here are the cheapest (`claudeRun_w023Part1.m` to `Part5.m`, compared by `claudeRun_w023Table.m`; the third script with 1 map, 1 mission and 3 obstacle sizes). **What changed:** in the weighting script 62 of 70 routes, all but one where the weight is below 1; the old ones cost up to 1.78 times the cheapest. In the two others the width-based first route, and with it the later steps: in the replanning script (map 7, mission 1) the smoothed first route is 38.8 long instead of 52.3, and the replanned rest costs 24.3 instead of 23.5; in the animation the smoothed route is 29.2 instead of 27.2 and the rest is unchanged. Where the plain distance is planned, nothing changed.

### W021 and W022: the A\* functions call AStar's library, 2026-12-24
AStar's latest release that evening was AStar_2026_12_24c, one newer than its request names; all checks used it. "Best" is MATLAB's own shortest path (`distances`).
- **W021, 15 files** (3 medial-axis functions, 12 scripts): every route is the same as with the deprecated planner. Its costs were wrong wherever the heuristic was zero, as on the whole medial axis (B019), and are right now. (`scratch\claudeRun_w021CompareA.m` to `C.m`)
- **Random graphs:** 900 cost graphs, all identical. 6,000 planning problems, in 2D and 3D: the new functions give the best cost in all, the old ones in 5,794 (they miss with several finishes, or with legs that cost more than their length). (`claudeRun_w022Random.m`)
- **3D scripts, on 4 obstacles, and the 3D demo:** same cost everywhere; one route differs, with the same cost (a tie). (`claudeRun_w022CompareD.m`)
- **Medial axis:** all routes are the best now. 8 of the 35 checked changed: 6 of 11 in `script_test_voronoi_planning` (up to 12 percent cheaper) and 2 in `script_test_voronoi_planning_alt_paths_from_node`. (`claudeRun_w022CompareB.m`)
- **2D scripts:** no route changed. Where the weights are used, the route is often not the best, before and after: B021. There the old cost also held the start point's own entry in the cost graph (9010 instead of 10); no script uses that number. (`claudeRun_w022CompareA.m`, `E.m`)
- **`script_test_polytope_canyon` and `..._canyon_replan`** add reachability to the heuristic on purpose, so a route there need not be the cheapest either; not a fault, not changed.
- **Tests:** 37 scripts, 416 sections pass, none fail (the animation test is left out). Two new cases fail with the old functions. The whole demo ran from a fresh copy with its installer: 64 s, 310.8 MB of libraries.
- **Stop with an error, before and after:** `script_test_polytope_canyon_replan` when its loops are shortened as here, `script_test_voronoi_planning_alt_paths_local` (W016), and `script_test_alternate_path_generation`, in a MapGen call ("Buffer distance argument must be ... finite"), which was not on any list before. (`claudeRun_w022OldStops.m`)
- **Left:** the app `app_gui_cost_function_tuning_front_end.mlapp` still calls the deprecated copy; it can only be changed in App Designer. `script_demo_BoundaryXp.m` has its own library list and was not given AStar (W002).

### B014 to B020: closed 2026-12-24, merged as d2a6c0e (MRG5)
*Written before the merge: "waits for the merge" below is over.*
- **B014 The 3D demo and five 3D scripts still use the deprecated `fcn_visibility_graph_3d_global`, which can let an edge into an obstacle through a corner (as B013 did).** Found 2026-12-23 21:15 (`Project_BoundedAStar\scratch\claudeRun_b013Timing.m`). **Fix:** the six files call `fcn_Visibility_3dGraphGlobal`; on branch `claude/2026-12-23-b014-3d-demo`, waits for the merge (MRG5). **Checked 2026-12-24, old and new graph in each script** (`scratch\claudeRun_b014*.m`):
  - Demo (cost 11.193) and rectangle script (cost 21): graphs, routes and costs are equal.
  - Goal sorting and thread-pulling, on 4 obstacles: run to their end, same route and cost, with 6 to 10 percent more edges. At full size both need too much time or memory.
  - Potential field, small (full size) and large (4 obstacles): 14 and 144 more edges; both stopped later, at the planner call, until B015 was repaired.
  - Against a separate calculation, no edge of either graph goes inside an obstacle, so these maps do not show the fault itself; `claudeRun_b013Timing.m` does.
- **B015 The deprecated `fcn_algorithm_Astar3d` gives a wrong cost with several goals (as B007 did), and six 3D scripts call it.** Found by reading 2026-12-23, confirmed by running 2026-12-24 03:15 (`scratch\claudeRun_b015Repro.m`). **Repro:** the case of BUG 90007, two goals. **Expected:** cost 10. **Actual:** 9.2426; the route is right, and with one goal the cost is right too. **Fix (2026-12-24 14:18, waits for the merge):** the six scripts call `fcn_BoundedAStar_Astar3d`. The two potential-field scripts also got a cost graph; its cost is x-y distance, which the planner itself used when they were written (commit dfb68f6 took it out). **Checked, old and new planner on the same graph in every script** (`scratch\claudeRun_b015Small.m`, `...Field.m`, `...Phantom.m`, `...Phantom10.m`; maps cut to 4 or 10 obstacles, except the rectangle and small potential-field scripts):
  - All six run to their end, and every route is the same as before.
  - Two costs were wrong and are right now: potential field 1.0 → 1.011187, thread-pulling 1.0 → 1.016071. The right values are the costs added up along the route. All other costs did not change.
- **B016 `fcn_BoundedAStar_Astar3d` refused a phantom goal,** although README3D.md says it takes one. Found 2026-12-24 at about 14:10, while repairing B015: `script_test_3d_polytope_multiple` stopped. **Cause:** the input check allowed no NaN, and a phantom goal has NaN for x, y and t. **Fix (waits for the merge):** only the ID must be a number. **Guard:** BUG case 90016, which failed before the repair; it also checks that a goal without an ID is refused.
- **B017 The bounded planner could find no route, although there was one.** Found 2026-12-24 at about 14:36 by the first cases with known answers (W003). **Repro:** one long wall with corners (50,-100), (51,50), (50,200), (49,50), start (0,50), finish (100,50). **Expected:** a route of 316.23 past one end. **Actual:** no route. **Cause:** the line meets the wall exactly in its side corners. `fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath` then stops inside its `try` and falls back on twice the straight distance, here 200, which is less than the best route; the planner searches only up to that. A second form: when the failure comes after the first obstacle, it doubled only the rest of the line and gave 80 where the straight line alone is 100 (the planner still found the best route on that map). **Fix (waits for the merge):** the fallback is the straight line plus half of every crossed obstacle's perimeter, and at least twice the straight line. That is always long enough when obstacles do not overlap. **Guard:** BUG case 90017, which failed before.
  - **Checked:** four wrong versions of the function, made on purpose, each fail the new test; 392 lines through a random map agree with a separate calculation (`scratch\claudeRun_b017After.m`, `claudeRun_w003Bound.m`). All function tests: 413 sections pass, none fail (the animation test is left out).
  - **Not changed:** the deprecated copy `fcn_bounding_ellipse_min_perimeter_path` has the same fallback (read, not run); only the deprecated planner uses it, and no current code calls that since 14:56 (Sean's go). Four scripts moved to the current planner, with the same routes and costs, old and new side by side (`scratch\claudeRun_b018Setups.m`, `...Inside.m`, `...Fourth.m`). The drawn-map script was run only with a one-box map in place of its missing helper script.
- **B018 `fcn_BoundedAStar_Astar` never ends when there is no route.** Reported 2026-12-24 14:02 by AStar (its W014), confirmed here at 17:42 (`scratch\claudeRun_w020Claims.m`: still running after 15 s). **Cause:** the loop goes on while some point is not open, which stays true when every point has been tried. **Expected:** cost inf and an empty route, as `Astar3d` gives. **Fix (waits for the merge):** the same as in `Astar3d`. **Guard:** BUG case 90018, and TEST case 20001: 300 random graphs, with and without a route, agree with MATLAB's own shortest path. All new cases failed before. All function tests: 415 sections pass, none fail (the animation test is left out).
- **B019 `fcn_BoundedAStar_Astar` takes the cost of the last leg from the heuristic, not from the cost graph** (as B007 did). Same source, confirmed. **Repro:** heuristic of zeros, route through point 1. **Expected:** 10. **Actual:** 5. **Fix (waits for the merge):** the cost graph is used. **Guard:** BUG case 90019.
- **B020 `fcn_BoundedAStar_generateCostGraph` stops when given a figure number:** "Unrecognized function or variable 'costgraph'" (line 220). Same source, confirmed. **Cause:** the plot was never written. **Fix (waits for the merge):** it shows the points, colored by the heuristic cost. **Guard:** BUG case 90020.

### The night of 2026-12-23: tests and bugs
All 36 function test scripts (the animation test is left out: it writes a GIF), run hidden from a snapshot of this branch: **385 sections pass, none fail**. At the start of the night it was 25 scripts, 283 and 2. Many sections are empty headings; the ones with checks are what counts. (`Project_BoundedAStar\scratch\claudeRun_w009CheckPart1.m` to `Part3.m`)

The whole main demo, with its installer, ran from a fresh copy: 41 s, 326.9 MB of libraries, among them VGraph_v2026_12_23. (`scratch\claudeRun_w014FreshDemo.m`)

Each bug below has a test that failed with the old code and passes now:
- **B001** (route through obstacles) **closed 2026-12-23 04:59:** VGraph_v2026_12_23 is released; with it, 134 sections of the planner's tests pass and none fail. (`scratch\claudeRun_b001Release.m`)
- **B006** (two failing 3D tests): (1) the `Astar3d` demo case gave 3D obstacles to the 2D visibility function; it uses the 3D one now, and checks its route. (2) The `3dGraphGlobal` demo case stopped on purpose, with the message that not all vertices see each other. That is right, not an error: two points at the same time cannot be joined, and the speed limit removes others.
- **B007** With several goals, `fcn_BoundedAStar_Astar3d` could give a cost that belongs to another goal than the one reached. Example in the test: 10 is right, the old code gave 9.24.
- **B008** `fcn_Visibility_3dGraphGlobal` (and `3dGraphAddPoints`) blocked some free edges, because its tolerance was smaller than the rounding error. On a map of 100 by 100 with three obstacles, 10 to 108 of about 400 to 1400 free edges were blocked; now none. In that check it allowed no edge through an obstacle; a rare case that it does allow was found later (B013). Test: every edge is compared with an independent calculation.
- **B009** The medial-axis planner stopped with an error when the start, finish or replanning point was nearest to a junction of corridors.
- **B010** `fcn_MedialAxis_replanWrapper` did not block the corridor when the first route had started inside it: the new route went back to the junction and through the blocked corridor.
- **B011** `fcn_Visibility_3dGraphAddPoints` stopped with an error when two of the added points could see each other. (Seen failing in a run before the repair; the test was written after it.)
- **B013 `fcn_Visibility_3dGraphGlobal` could let an edge into an obstacle through a corner, and stopped on some times.** Found 2026-12-23 06:05, while repairing B012, **closed 2026-12-23 21:41, merged as d736cd9.** Both 3D functions now share one check, `fcn_Visibility_3dEdgesThroughObstacles`, which has its own test (also moving and concave obstacles). **Guard:** BUG case 90013, which failed with the old code. **Same answers otherwise:** on three maps of up to 252 points, old and new graphs are equal edge for edge. **Speed:** 1.7 s instead of 3.6 s for 252 points. Two 3D scripts and several tests call this function; the 3D demo and the other 3D scripts call its deprecated older copy, `fcn_visibility_graph_3d_global` (B014). **Repro:** `Project_BoundedAStar\scratch\claudeRun_b012Global.m`, a standing box from (40,40) to (60,60). (1) Edge from (20,20) at time 0 to (60,60) at time 10, which meets the corner at exactly time 5, a time step. **Expected:** no edge. **Actual:** an edge. (2) A start at time 1.3, between the time steps, on the corner. **Expected:** a graph. **Actual:** an error at line 339. **Cause:** it tested only the middle of an edge, and found an obstacle only at times that are on its own grid.
- **B012 `fcn_Visibility_3dGraphAddPoints` could let an edge pass through an obstacle.** Found 2026-12-23 05:24, **closed 2026-12-23 21:41, merged as d736cd9.** The obstacles are a new optional last input. Older calls still work, but they stay unsafe and show a warning. **Guard:** TEST case 20001 and BUG case 90012 in its test; both failed with the old function. **Independent check:** 9,212 edges of points at random places and times on four maps, none unsafe, none wrongly blocked (`scratch\claudeRun_b012Independent.m`).

**All function tests again, 2026-12-24, after a MATLAB update** (R2025b Update 7): at 03:20, 37 test scripts, 398 sections pass, none fail; at about 14:15, after B015 and B016, 399 pass, none fail (the animation test is left out, as before).

Seen, not changed:
- `fcn_Visibility_3dGraphGlobal` blocks some edges that only run along an obstacle's surface, and keeps others like them: 1,558 blocked on the map of `script_test_potential_field_hybrid_small`, where 6,661 edges that lie wholly on a surface are kept. The deprecated copy blocks the same number. This is safe, but a route may get slightly longer. (measured 2026-12-24, `scratch\claudeRun_b014CloseSmall.m`)
- `Astar` and `Astar3d` stop as soon as an explored point sees a goal. Where a leg can cost more than the heuristic says, the route may not be the cheapest: in AStar's example it takes a direct leg of 30 where 10 is possible (run 2026-12-24, `scratch\claudeRun_w020Demo.m`; since B019's repair the reported cost says 30). It waits for AStar's design. With costs that are plain distances the route is the shortest (TEST case 20001 of `Astar`).
- With several goals, `Astar3d` takes the first goal it can reach, which need not be the best one. (read) README3D.md describes the phantom goal as the way around this. AStar measured it (its W014, not repeated here): the best of 3 goals missed on 185 of 800 random graphs, with the phantom goal on none.
- Medial axis: when the finish is ahead in the same corridor, replanning does not block the way straight to it (noted in the function).

### W002: what is left from BoundaryXP, 2026-12-23 05:28
From the file names, the commit that removed the functions (0240cdc) and a search for the names in all `.m` files. None of these files was opened. No current code uses any of them.

**Belong to BoundaryXP (27 files):**
- `script_demo_BoundaryXp.m`, `README_BOUNDARYXP.md` (2)
- `BoundedAStarData/Wind_Maps/`: all of it (14)
- `Test_Fixtures/BUG_90001` to `BUG_90006`: the files of `expandReachabilityWithWind`, `pathCalculationBackToStart` and `reachabilityWithInputs` (10)
- `Data/BUG_90006_fcn_BoundedAStar_pathCalculationBackToStart.mat` (1)

**Nothing here uses them, but whose they are is not clear (24 files):**
- `BoundedAStarData/Polytope_Maps/`: 9 maps with pictures (18), uploaded by Kaelea Hayes on 2025-08-21 as "pre-generated maps"
- `Data/DATA_fcn_VGraph_…` and `DATA_fcn_Visibility_…` (4) and `DATA_testing_fcn_VGraph_findEdgeWeights.mat` (1): the names say VGraph
- `Data/matlab_workspace.mat` (1)

### W013: the exploratory scripts, 2026-12-23 05:22
They have no known answers: "runs" means only that no error came. Run in snapshots, most with long loops shortened (`scratch\fcn_INTERNAL_w013Explore.m` lists what was shortened).
- **Run to their end now:** `script_test_concave_visibility_and_planning`, `script_test_polytope_canyon`, `script_test_vgraph_compression`, `script_test_polytope_canyon_replan` (in full, 13 minutes), `script_test_polytope_canyon_replan_with_dilation`, `script_test_voronoi_compare_vgraph_corridor_width`, `script_test_voronoi_planning`, `script_generate_through_at_vertices_data`. Also two more with the same old call: `script_basic_map_gen_and_path_planning` and `script_repeated_basic_map_gen_and_path_planning`.
- **Wait for MapGen (W014):** `script_planning_performed_at_multiple_costs` and `script_test_linear_occupancy`. With MapGen's field name repaired in copies, both run.
- **Not changed (Q024):** `script_planning_performed_on_drawn_map` calls `script_ui_manuallyDefineMapLayers`, which exists nowhere. Its planner call was moved to the current planner on 2026-12-24.

**Not on Sean's list, only tried (W016); nothing changed, except where noted:**
- Run: `script_test_3d_intersection_checking_multiple_facets`, `script_test_3d_rectangle`, `script_test_3d_polytope_multiple`, `script_test_voronoi_planning_alt_paths`, `script_test_voronoi_planning_alt_paths_from_node`.
- `script_test_3d_polytope`: asks whether to replace an existing GIF, which a hidden run cannot answer.
- `script_test_potential_field_hybrid` (line 110) and `..._small` (line 83): an old way of calling the 3D planner, without cost graph and heuristic. Repaired 2026-12-24 with B015; both run to their end (the larger one on 4 obstacles).
- `script_test_voronoi_planning_alt_paths_local` (line 45): gives the planner several start points at once.
- `script_basic_map_gen_and_path_planning_starting_in_obstacle` (line 15): the map's stretch in the wrong place, as in the two basic scripts. Repaired 2026-12-24; it runs to its end.
- `script_test_3d_polytope_multiple_goal_sorting_heuristic` and `..._threadpulling`: run to their end on a map cut to 4 obstacles (2026-12-24). At full size the first ran for more than 5 minutes; three full-size 3D scripts at once ran out of memory on 2026-12-23.

### W003: baseline of the test suite, 2026-12-22 23:23
Run hidden in `Project_BoundedAStar\scratch\w003_copy\BoundedAStar`, code as in commit 406ef29, MATLAB R2025b, with DebugTools_2026_12_14, MapGenClass_v2025_11_21, VGraph_v2025_11_21, PathClass_v2026_06_01, PlotRoad_v2026_12_20, GeometryClass_v2026_06_01 (326.7 MB on disk). Failures are recorded, not fixed (D006).

| Suite | Test scripts | Sections | Pass | Fail | Error |
|---|---|---|---|---|---|
| Before the rename | 2 | 24 | 19 | 1 | 4 |
| After the rename | 3 | 34 | 28 | 2 | 4 |

The sections that did not pass, and why, are in this file's version of commit c178482. All of them are repaired since (B001, W009).

**The whole suite again, 2026-12-24 14:28** (`scratch\claudeRun_w003FullSuite.m`, in a snapshot, R2025b Update 7): 6 test scripts, 72 sections, 72 pass; at about 14:39, with the new cases, 86 of 86. Its own checks: "1 m-file in root folder" FAILED (2 found, W002), the others pass. It also warns that `polytopeCalculateDualPerimeters` and `polytopePointGapLocation` do not read this repo's own debug flags (`MATLABFLAG_BOUNDEDASTAR_…`); seen, not changed.

## Finished (newest first)
- 2026-12-27 W031 The seven timespace functions come from the Timespace library (`fcn_Timespace_…`, release Timespace_2026_12_27), and four 3D studies went there (Sean, Q055). B028 closed. Closed by the release BoundedAStar_2026_12_27, with W030, W032 and W033.
- 2026-12-27 W032 The straight planner comes from the PlannerTools library (`fcn_PlannerTools_planStraightPath`, release PlannerTools_2026_12_27). On branch claude/2026-12-26-after-release.
- 2026-12-27 W030 The three 3D visibility functions come from the VGraph library (`fcn_VGraph_3d…`, release VGraph_v2026_12_26). Same branch.
- 2026-12-26 W031, first half: the medial-axis planner comes from the MedialAxis library (release MedialAxis_2026_12_26); the last copies here are in `Archive/MedialPlanner/`. On branch claude/2026-12-26-after-release. Its second half, Timespace, is the entry above.
- 2026-12-26 W033 The 51 old functions and 12 old tests are gone from `Archive/` (Sean, Q054 A). Searched first: no code calls them; the tuning app names two of them, only in its history. The release BoundedAStar_2026_12_26 holds them. On branch claude/2026-12-26-after-release.
- 2026-12-26 The first release, BoundedAStar_2026_12_26, is on GitHub (published 05:56). It holds MRG8, merged as 5454e92.
- 2026-12-26 T001 The three demos: "The demos look good. Minor comment: avoid dotted lines please" (Sean, 05:35). The bounded-search demo and two plots have solid lines now.
- 2026-12-26 MRG7 merged as f49ea82, with W014, W025 to W029 and B025 to B027. "Branch claude/2026-12-25-after-mrg6" below means this commit.
- 2026-12-26 W029 `Functions/ToAStar/` is empty: three functions that call the AStar library are in `Functions/`, two of them with new names; two extras, the old demos and outside course files are in `Archive/`, the tuning app in `Studies/`. On branch claude/2026-12-25-after-mrg6.
- 2026-12-26 W028 The nine functions that stay here follow function template v1.2, and the test suite covers the subfolders too. B025 and B026 repaired. Same branch.
- 2026-12-26 W027 The main demo has the template's menu, with three demos and their explanations. Same branch.
- 2026-12-26 W026 The five shared functions come from the PlannerTools library (release PlannerTools_2026_12_26); the old names still work for one release. On branch claude/2026-12-25-after-mrg6.
- 2026-12-25 W025 The six functions that stay here take options by name, and still by position (Sean, Q050 B). Both forms are tested to agree. At most 0.4 ms slower per call (planner on one box: 4.6 instead of 4.2 ms). The others get the new form when they move.
- 2026-12-25 W016 Two studies repaired, one archived (Sean, Q044 A). `..._alternate_path_generation` had a second fault: from its second mission on, its plots showed alternate routes of the first. Both run to their end in full. `..._polytope_canyon_replan` still stops when its loops are shortened, not in full (run in full on 2026-12-23).
- 2026-12-25 W002 The 24 unused data files are in `Archive/UnusedData/` (Sean, Q043 A).
- 2026-12-25 W004 The move plan is reviewed and approved (Sean, Q045 to Q048); the Kit is told. The first move is W026.
- 2026-12-25 W014 MapGen's release MapGenClass_v2026_12_24 repairs the three faults reported from here (REQ_BoundedAStar_W014). Four studies no longer change folder to load their map (Sean, D017). Checked: maps 1 to 9 have the same shapes, starts and finishes from any folder; only the cost of maps 2 to 6 differs, which is random at every call. `script_study_voronoi_planning` keeps its own boundary, since MapGen's is larger and tilted. On branch claude/2026-12-25-after-mrg6.
- 2026-12-25 W024 The repo follows the IVSG template: all 7 steps of the plan (D014 to D016). Merged as dea1b3f (MRG6). What was left for later is W025.
- 2026-12-25 W003 The test suite runs every test it should and prints no FAILED line, since one demo is left in the root folder. Commit 98ad4d9, merged as dea1b3f (MRG6).
- 2026-12-24 W023 Three corridor-width scripts weigh the heuristic like the cost and find the cheapest routes (B021). Merged as dea1b3f (MRG6).
- 2026-12-24 W022 `Astar`, `Astar3d` and `generateCostGraph` call AStar's library inside; the demo installs it (AStar's request REQ_AStar_W006). Commit 1245e9f, merged as dea1b3f (MRG6).
- 2026-12-24 W021 Three medial-axis functions and 12 scripts call the current 2D planner. Same branch.
- 2026-12-24 MRG5 merged as d2a6c0e, with W017, W018, W019 and W020 below, the skipped test's full name and first known answers (part of W003), and 15 more old functions in `Archive/`.
- 2026-12-24 W020 AStar's request REQ_AStar_W014: three faults in the 2D A* functions repaired (B018 to B020). Its fourth point, stopping at the first goal seen, goes with W022.
- 2026-12-24 W019 Six 3D scripts call the current 3D planner (B015, B016).
- 2026-12-24 W018 VGraph's request REQ_VGraph_W024: one line corrected in `script_Path_Planning_testing`.
- 2026-12-24 W017 The 3D demo and five 3D scripts call the repaired visibility function (B014).
- 2026-12-23 MRG4 merged as d736cd9: B012 and B013, 3D edges through obstacles. Their entries are under Bugs.
- 2026-12-23 W012 HighSpeedSteadyState's request REQ_HighSpeedSteadyState_W006 is Done (receipt in its mailbox). Which planner it should call later depends on W004.
- 2026-12-23 MRG3, the night branch, merged as 928ae33; "night branch" below means this commit.
- 2026-12-23 W015 First tests for all 11 medial-axis functions, with answers worked out by hand (night branch). They found B009 and B010.
- 2026-12-23 W013 Nine exploratory scripts repaired (night branch); two of them wait for MapGen (W014).
- 2026-12-23 W001 README.md and README3D.md name functions, folders and libraries that exist today; every name was looked up (night branch).
- 2026-12-23 W009 Calls to names that no longer exist repaired; merged as c178482 (MRG2), with B002, B003, B004 and B005.
- 2026-12-23 W011 VGraph's request REQ_VGraph_W016 answered (receipt in VGraph's mailbox).
- 2026-12-23 W005 All five sibling repos have answered; Greedy came last. The answers are in the move plan, section 4.9.
- 2026-12-23 W010 VGraph told, by REQ_BoundedAStar_W010, that its fix and the B001 repair work together. Its release came the same night (VGraph_v2026_12_23).
- 2026-12-23 W008 VGraph's requests REQ_VGraph_W009 and REQ_VGraph_W014 answered (receipts in VGraph's mailbox); the check found the cause of B001.
- 2026-12-23 W007 Answers sent to VGraph and HighSpeedSteadyState, to questions in their receipts (REQ_BoundedAStar_W007; no reply needed).
- 2026-12-23 W006 AStar's request REQ_AStar_W001 answered: all four helper functions its planner lacks have versions here or in VGraph (receipt in AStar's mailbox).
- 2026-12-20 Project set up from Claude_BrennanStarterKit (core, matlab).
