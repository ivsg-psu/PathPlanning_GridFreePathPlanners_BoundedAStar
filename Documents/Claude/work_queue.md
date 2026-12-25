# Work queue: BoundedAStar   (updated 2026-12-25)
Next IDs: Q034 · S001 · W025 · D016 · T001 · B025 · L002 · R001
<!-- Kit v0.9. The kit's startup hook shows Claude this file from the top down to the Item notes, Finished or Done section, each line cut at about 260 characters: keep the important parts near the top, and every card shown (the start-up text ends with "cut for length" when it is not; long sections go below Item notes). The priorities are cards: skill session-handoff and its cards.md (template, fields, rules; Kit W084). Claude updates the ID ledger in the same edit that assigns an ID. -->

## Goals
*Two to five goals: what will be true, for whom, and what shows it is reached. Every card names one. Claude drafts them marked (draft); the user confirms.*
- **G1 A new group member can find, run and understand the current planners from the READMEs.** Done when: every function and file the READMEs name exists in this repo or in a repo they name, and the demo runs from a fresh clone.
- **G2 The current planner functions can be trusted, because their tests really run.** Done when: `script_test_all_functions` finds a matching test for every function directly in `Functions/`, and all of them pass.
- **G3 (draft) The repo holds only bounded A\* work and the planners Sean wants kept with it.** Done when: Sean has decided where each `Functions/To…` folder and the BoundaryXP leftovers belong, and they are there.

## Names
*Names a cold reader (who knows the user's projects but not this session) would not know.*
- **BoundaryXP** (draft): wind and reachability functions, removed from this repo by Kaelea Hayes in commit 0240cdc (2026-06-23); they have their own repo now (Sean, D009).
- **VGraph** (draft): the separate repo that now holds the 2D visibility graph functions.

## Priorities
*As of: 2026-12-25 00:10*
*One card per open W- or T-item, ranked in the user's order (#1 first). Status is Now, Waiting, Paused, Blocked or Someday; Next by is the user's first name, Claude, or a repo. Fields and rules: skill session-handoff, cards.md.*

### #1 Sean has a plan for moving the supporting functions to the repos of their methods
*The Kit asked for this plan. Sean answered its questions on 2026-12-23, and the functions are sorted into staging folders in this repo. Nothing has moved to another repo.*
- **Status:** Now
- **Goal:** request from _Kit; also G3 (draft)
- **What:** Review `Documents/Documentation_BoundedAStar_functionMoves.md`: section 4 (which repo gets which function), section 5 (Claude's advice: no new repo for the shared functions yet) and section 6 (what each staged method still lacks).
- **Why:** Many functions here serve other planning methods; moving them without a plan would break their callers.
- **How:** Sean reads the three sections and says what to change.
- **Then:** Claude tells the Kit that the plan is done (request REQ__Kit_W097). Each move comes later, on Sean's go.
- **Next by:** Sean
- **Next:** Read section 5 first; say whether the shared functions follow Claude's advice.
- **Sean's part:** Light: one review
- **Duration:** Sean 20 min (estimate)
- **Can start:** now
- **As of:** 2026-12-23 21:45
- **ID:** W004

### #2 Nothing left over from BoundaryXP is here by accident
*BoundaryXP lives in its own repo (Sean, 2026-12-23). Claude has listed what is left of it here; nothing is removed.*
- **Status:** Now
- **Goal:** G3 (draft)
- **What:** Mark the file list under Item notes, W002: 27 files that look like BoundaryXP's by name, and 24 that nothing here uses.
- **Why:** The BoundaryXP demo sets up functions that are no longer here, and because it sits in the root folder, the test suite's check for one demo fails.
- **How:** Sean marks the list. Before anything is removed, someone checks that the BoundaryXP repo has the files.
- **Then:** Claude removes only the marked files, in a commit that Sean reviews. The root folder holds one demo again.
- **Next by:** Sean
- **Next:** Mark the list: remove, keep, or ask BoundaryXP first.
- **Sean's part:** Light: one look at the list
- **Duration:** Sean 5 min, Claude 5 min (estimates)
- **Can start:** now
- **As of:** 2026-12-23 21:45
- **ID:** W002

### #3 The test suite runs every test it should, and its root-folder check passes
*The suite finds a test for all six functions directly in `Functions/` since the last one got its full name back (Sean, D010), and that test checks results now (it found B017). The whole suite ran on 2026-12-24: 86 sections pass, none fail. One check is left.*
- **Status:** Blocked
- **Goal:** G2
- **What:** The suite's check for exactly one m-file in the root folder fails while `script_demo_BoundaryXp.m` is there.
- **Why:** A check that always fails hides a new failure.
- **How:** It ends when the BoundaryXP demo leaves.
- **Then:** The suite runs without a FAILED line.
- **Next by:** Sean
- **Next:** Mark the BoundaryXP list (W002).
- **Sean's part:** Light: the BoundaryXP list
- **Duration:** Claude 5 min (estimate)
- **Can start:** after the BoundaryXP leftovers are gone
- **Waits on:** Sean's marks on the BoundaryXP list (W002)
- **As of:** 2026-12-24 14:42
- **ID:** W003

### #4 MapGen repairs three small faults that stop scripts here
*Found while repairing the exploratory scripts. MapGen took the request on 2026-12-24 (its W012): the first fault is fixed there, the other two are being fixed, all for one new release.*
- **Status:** Blocked
- **Goal:** G2
- **What:** Waiting for a MapGen release that repairs a renamed statistics field, map files that are found only from MapGen's own folder, and map 6 with a boundary (request REQ_BoundedAStar_W014).
- **Why:** `script_planning_performed_at_multiple_costs` and `script_test_linear_occupancy` stop until the first is fixed. With patched copies both run.
- **How:** MapGen's session answers in a receipt; the fix comes in a release.
- **Then:** Claude removes the workarounds here (search for `startFolder` in `Functions/`).
- **Next by:** MapGenClassLibrary
- **Next:** Publish the release.
- **Sean's part:** Light: make the release when MapGen asks for it
- **Duration:** Claude 5 min after the release (estimate)
- **Can start:** after MapGen's release
- **Waits on:** MapGenClassLibrary
- **As of:** 2026-12-25 00:10
- **ID:** W014

### #5 The last exploratory scripts run, or are retired
*Claude tried the scripts that were not on Sean's list of 2026-12-23. The two potential-field scripts have run since the repair of B015, and the one that starts inside an obstacle since it uses the current planner; the others are unchanged.*
- **Status:** Someday
- **Goal:** G2
- **What:** Four scripts: one stops with an error, one asks a question that a hidden run cannot answer, and two run on a small map but need too much time or memory at full size. The list is under Item notes, W013.
- **Why:** They hold research examples, but no test uses them, so nobody notices when they stop.
- **How:** Sean says which to keep; Claude repairs those.
- **Then:** The kept ones run from start to end; the others go to the Archive folder.
- **Next by:** Sean
- **Next:** Say whether these are worth repairing.
- **Sean's part:** Light: one choice
- **Duration:** Claude 20 min (estimate)
- **Can start:** someday
- **As of:** 2026-12-24 14:56
- **ID:** W016

### #6 BoundedAStar follows the IVSG template, names included
*Sean asked for the comparison on 2026-12-24. It found 19 differences and made a plan of 7 steps. Steps 1 to 3 are done (Sean, D015); 4 to 7 are open. The card stands last only because it is new; the rank is Sean's.*
- **Status:** Now
- **Goal:** G1
- **What:** Carry out the plan in `Documents/Documentation_BoundedAStar_templateMigration.md`: still to do are the four names, the research scripts, the README parts and the large file.
- **Why:** Newcomers still meet unfamiliar names, and research scripts among the functions.
- **How:** Step by step on a branch, all function tests before and after each step.
- **Then:** Later work: options by name (`FigNum=`) without breaking old calls, and input checks without DebugTools.
- **Next by:** Sean
- **Next:** Confirm the four new names (section 3.1 of the plan) and say go for step 4.
- **Sean's part:** Light: one go, and later the large file and the BoundaryXP list
- **Duration:** Claude about 1.5 h for steps 4 to 7 (estimate)
- **Can start:** now
- **As of:** 2026-12-25 00:10
- **ID:** W024

## Waiting on the user
*Only what is still undecided or untested; answered items come off as soon as they are read. A BUG answer closes the test and the fix becomes a card.*
### Questions
*Self-contained: files, items, options (recommended first), what each leads to.*
- **Q006** Where does Sean back up `LargeData/`? The folder does not exist yet, so this can wait until it does.
- **Q008** Which related repos may Claude read on this PC, and at which full paths? Candidates: MapGenClassLibrary, PathClassLibrary, PlotRoad, GeomClassLibrary, DebugTools. Goes in CLAUDE.local.md. Not needed so far: the installed releases in the scratch copy were enough.

### Reviews
- `Archive/README.md`: 51 old functions, one row each, for Sean's review (Q017, D009, D011). Nothing is deleted before that.
- `Project_BoundedAStar\delete_ready.txt`: 75 of Claude's old test copies, about 2.7 GB (listed 2026-12-24 20:39; the earlier list is done). Sean runs the kit's clean-up script when it suits.

### Tests to run
*T-step ranges and the design file they are in.*
- 

## Bugs (open)
*Full B-items are kept here until closed (skill debugging).*
- **B024 The test of `fcn_BoundedAStar_animateTimespacePathPlan` cannot run.** Found 2026-12-24 at about 23:55 by running it. **Repro:** run `script_test_fcn_BoundedAStar_animateTimespacePathPlan`. **Expected:** it ends. **Actual:** it stops at line 87, "Unrecognized function or variable 'verts_with_ids'". Later lines also use `route_dense` and `polytopesNew`, which are never made. The file has one commit (fbf0994), so it never ran. Until now it was left out of every test run "because it writes a GIF", which hid this. The function itself does run, in the 3D scripts. Not repaired: a repair should also write its GIF to a temporary folder. (B001 to B023 are closed; see Item notes.)

## Rules learned (to place into the kit)
*`L### (<who>, YYYY-MM-DD HH:MM) "<their words>" → proposed layer: global / skill / project`*
- L001 (Sean, 2026-12-24 14:00) "If it's a small number, say less than 5, let's wait to do a merge until later. Generally, Sean does a merge under one of 3 conditions. If there's a shutdown about to occur, if there's a release, or if there's more than roughly 10 commits." → proposed layer: global (skill git-workflow §1, "Merge or just commit?"). Until then it holds in this repo: Claude counts with `git log --oneline origin/main..HEAD` before asking for a merge, and keeps further work on the same branch.

## Item notes
*Longer records of cards, by ID, when a card would grow too long.*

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
- 2026-12-24 W023 Three corridor-width scripts weigh the heuristic like the cost and find the cheapest routes (B021). On branch claude/2026-12-24-astar-release, not merged yet.
- 2026-12-24 W022 `Astar`, `Astar3d` and `generateCostGraph` call AStar's library inside; the demo installs it (AStar's request REQ_AStar_W006). Commit 1245e9f on branch claude/2026-12-24-astar-release, not merged yet.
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
