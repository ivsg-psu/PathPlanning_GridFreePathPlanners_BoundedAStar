# Work queue: BoundedAStar   (updated 2026-12-23)
Next IDs: Q023 · S001 · W014 · D009 · T001 · B007 · L001 · R001
<!-- Kit v0.9. The kit's startup hook shows Claude this file from the top down to the Item notes, Finished or Done section, each line cut at about 260 characters: keep the important parts near the top, and every card shown (the start-up text ends with "cut for length" when it is not; long sections go below Item notes). The priorities are cards: skill session-handoff and its cards.md (template, fields, rules; Kit W084). Claude updates the ID ledger in the same edit that assigns an ID. -->

## Goals
*Two to five goals: what will be true, for whom, and what shows it is reached. Every card names one. Claude drafts them marked (draft); the user confirms.*
- **G1 A new group member can find, run and understand the current planners from the READMEs.** Done when: every function and file the READMEs name exists in this repo or in a repo they name, and the demo runs from a fresh clone.
- **G2 The current planner functions can be trusted, because their tests really run.** Done when: `script_test_all_functions` finds a matching test for every function directly in `Functions/`, and all of them pass.
- **G3 (draft) The repo holds only bounded A\* work and the planners Sean wants kept with it.** Done when: Sean has decided where each `Functions/To…` folder and the BoundaryXP leftovers belong, and they are there.

## Names
*Names a cold reader (who knows the user's projects but not this session) would not know.*
- **BoundaryXP** (draft): wind and reachability functions, removed from this repo by Kaelea Hayes in commit 0240cdc (2026-06-23).
- **VGraph** (draft): the separate repo that now holds the 2D visibility graph functions.

## Priorities
*As of: 2026-12-23 04:13*
*One card per open W- or T-item, ranked in the user's order (#1 first). Status is Now, Waiting, Paused, Blocked or Someday; Next by is the user's first name, Claude, or a repo. Fields and rules: skill session-handoff, cards.md.*

### #1 The READMEs name functions that exist today
*README.md and README3D.md still use old function names; those files now sit in the DEPRECATED folder. Sean said on 2026-12-22 to leave this as it is and record it.*
- **Status:** Paused
- **Goal:** G1
- **What:** Replace the old names in README.md and README3D.md with the current ones, and correct the paths that moved: the cost-tuning app is in `Functions/ToAstar/`, and one script name is misspelled ("dialation"). README_MEDIALAXIS.md needs no name changes.
- **Why:** A reader who follows the READMEs lands on deprecated code.
- **How:** Take each new name from the revision history in `script_demo_BoundedAStar.m`, then check that the file exists. Keep the README's layout and voice.
- **Then:** Sean reviews the README changes on GitHub.
- **Next by:** Sean
- **Next:** Say when to start.
- **Sean's part:** Light: say go, then review the changes
- **Duration:** Claude 5 min, Sean 10 min (estimates)
- **Can start:** when Sean says so
- **Waits on:** Sean's go
- **As of:** 2026-12-22 20:46
- **ID:** W001

### #2 Nothing left over from BoundaryXP is here by accident
*The wind and reachability functions were removed on 2026-06-23, but parts that belong to them remain. Sean said on 2026-12-22 to leave this as it is and record it.*
- **Status:** Paused
- **Goal:** G3 (draft)
- **What:** Decide whether these stay: `script_demo_BoundaryXp.m`, `README_BOUNDARYXP.md` (a title only), the wind maps in `BoundedAStarData/Wind_Maps/`, the BUG_9000x files in `Test_Fixtures/` and `Data/`, and the folder name `Functions_CostCalculation` in both demo scripts.
- **Why:** The BoundaryXP demo sets up functions that are no longer here, and the main demo still asks for a folder that no longer exists. That stops the main demo: the demo's path call gives an error on the missing folder (run in the scratch copy with DebugTools_2026_12_14, 2026-12-22; the whole demo was not run).
- **How:** Sean says where BoundaryXP lives now; Claude then proposes what to remove or keep, file by file.
- **Then:** Claude makes the agreed changes on a branch; Sean merges.
- **Next by:** Sean
- **Next:** Answer Q004.
- **Sean's part:** Light: one answer, then a review
- **Duration:** Claude 5 min, Sean 10 min (estimates)
- **Can start:** when Sean says so
- **Waits on:** Q004 and Sean's go
- **As of:** 2026-12-22 20:46
- **ID:** W002

### #3 The test suite runs every test it should, and its root-folder check passes
*Claude found two problems by reading `script_test_all_functions.m`; the repo's saved log confirms the first. Sean said go on 2026-12-22, then asked for a search for file-changing calls before any run. The suite then ran in a scratch copy, before and after the rename (D006): both problems are confirmed, and the baseline is under Item notes, W003. On 2026-12-23 the test was renamed here (Q013 A), so the suite runs it; the root-folder check is left.*
- **Status:** Blocked
- **Goal:** G2
- **What:** (1) The test for `fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes` is skipped: its file is named `script_test_fcn_BoundedAStar_AstarBoundedSetupForTiledPolytopes.m` ("Astar", not "AStar"), and the suite matches names case-sensitively (line 381). (2) The check for exactly one m-file in the root folder (line 61) should fail, because `script_demo_BoundedAStar.m` and `script_demo_BoundaryXp.m` are both there.
- **Why:** A skipped test looks like a passing suite, so the setup function could be broken without anyone seeing it.
- **How:** Run the suite once to confirm both. Then rename the test file to match the function; the second problem ends if the BoundaryXP demo leaves the root folder (W002).
- **Then:** Claude runs the full suite again and reports the results; Sean merges.
- **Next by:** Sean
- **Next:** Decide where the BoundaryXP demo belongs (Q004); then the root folder holds one demo again.
- **Sean's part:** Light: one answer (Q004)
- **Duration:** Claude 2 min (estimate)
- **Can start:** when W002 is settled
- **Waits on:** W002
- **As of:** 2026-12-23 03:20
- **ID:** W003

### #4 Sean has a plan for moving the supporting functions to the repos of their methods
*The Kit asked for this plan (request REQ__Kit_W097). The first draft is written from this repo's code; the sibling repos have not been read. Nothing is moved.*
- **Status:** Waiting
- **Goal:** request from _Kit; also G3 (draft)
- **What:** `Documents/Documentation_BoundedAStar_functionMoves.md`, with the generated map beside it: what calls what, where each function should go, which are shared, and in what order to move them.
- **Why:** Many functions here serve other planning methods; moving them without a plan would break their callers, and the present tests would not show it.
- **How:** Section 2 of the plan says how the map was made and how to make it again.
- **Then:** Claude puts the siblings' answers into the plan, Sean reviews it, Claude commits it and reports Done to the Kit. Moves come later, each on Sean's go.
- **Next by:** Sean
- **Next:** Review section 4 of the plan and answer its three questions; all five siblings' answers are in it.
- **Sean's part:** Light: three questions (Q015, Q017, Q019), and a look at section 4 of the plan
- **Duration:** Sean 20 min (estimate)
- **Can start:** now
- **Waits on:** Q015, Q017 and Q019
- **As of:** 2026-12-23 04:00
- **ID:** W004

### #5 The documents name the high-speed path code by its new home
*HighSpeedSteadyState asked for this (request REQ_HighSpeedSteadyState_W006); no code here calls those functions.*
- **Status:** Paused
- **Goal:** G1; request from HighSpeedSteadyState
- **What:** The move plan is updated. Left: one table row in README.md (line 84), and one line in `Documents/steve_harnett_carry_over.md`, a historical text that is better left alone.
- **Why:** The README points readers to a repo that no longer holds the code.
- **How:** Change the README row together with the other README names (W001).
- **Then:** Claude reports Done in the receipt. The sender also asks which planner to call later; that waits on Q015 and Q019.
- **Next by:** Sean
- **Next:** Say when W001 may start.
- **Sean's part:** Light: one go
- **Duration:** Claude 5 min (estimate)
- **Can start:** with W001
- **Waits on:** W001
- **As of:** 2026-12-23 04:00
- **ID:** W012

### #6 No current code calls a name that no longer exists
*Step 0 of the move plan. Sean lifted the hold on 2026-12-23 (Q021 A). B001 came first and is merged. On branch `claude/2026-12-23-step0-broken-calls`, the functions, their tests, the 2D and 3D demos and 15 exploratory scripts are repaired. One script is left out: its helper exists nowhere (W013).*
- **Status:** Waiting
- **Goal:** G2
- **What:** Repair the calls to missing names in 25 scripts and 1 function (plan, section 3), in small groups: test leftovers from the Laps library; VGraph's renamed functions; MapGen's renamed functions; then the missing demo folder. Added on 2026-12-23: `fcn_geometry_findIntersectionOfSegments`, called by the straight planner, is no longer in a folder that the installer puts on the path, so the modes `straight through` and `through or around` stop with an error.
- **Why:** Tests that already fail cannot show that a later move broke something.
- **How:** One group at a time, each checked in the scratch copy against the W003 baseline. DebugTools calls only where needed.
- **Then:** One merge request when all of it is done; moves come after that, on Sean's go.
- **Next by:** Sean
- **Next:** Review and merge the branch (MRG2).
- **Sean's part:** Light: one merge
- **Duration:** Sean 10 min (estimate)
- **Can start:** now
- **Waits on:** the merge
- **As of:** 2026-12-23 04:13
- **ID:** W009

### #7 The exploratory scripts run again, or are retired
*Found while finishing W009: with the missing names repaired, nine scripts stop at something else, and one cannot be repaired.*
- **Status:** Paused
- **Goal:** G2
- **What:** Ten scripts; what stops each is under Item notes, W009.
- **Why:** They hold research examples, but no test uses them, so nobody notices when they stop.
- **How:** Sean says which are worth keeping; Claude repairs those one at a time, and the rest are listed as old code.
- **Then:** The kept ones run from start to end.
- **Next by:** Sean
- **Next:** Say which of the ten are worth keeping.
- **Sean's part:** Light: one choice
- **Duration:** Claude 10 to 20 min per script (estimate)
- **Can start:** after the W009 merge
- **Waits on:** Sean's choice
- **As of:** 2026-12-23 04:13
- **ID:** W013

## Waiting on the user
*Only what is still undecided or untested; answered items come off as soon as they are read. A BUG answer closes the test and the fix becomes a card.*
### Questions
*Self-contained: files, items, options (recommended first), what each leads to.*
- **Q003** Which units and axes should CLAUDE.md state? Most plots say km, one function says X-East and Y-North, some titles use m/s. A: km, x East, y North, third axis time in 3D. B: meters, x East, y North; the km labels become a gotcha. C: no fixed unit, whatever the map uses; x East, y North.
- **Q004** Where do the BoundaryXP functions live now (W002)? A: in their own repo (Sean names it). B: coming back here. C: dropped.
- **Q015, Q017 and Q019** (W004): full text and options under "Open questions" in `Documents/Documentation_BoundedAStar_functionMoves.md`. Q015: where do the straight, medial-axis and timespace planners go (replaces Q010; G3 stays a draft until it is answered)? Q019: where do shared functions go? Q017: retire the 23 unused deprecated functions?- **Q006** Where does Sean back up `LargeData/`? The folder does not exist yet, so this can wait until it does.
- **Q007** Which MATLAB version does this PC use, and where is it installed? Goes in CLAUDE.local.md.
- **Q008** Which related repos may Claude read on this PC, and at which full paths? Candidates: MapGenClassLibrary, VGraph, PathClassLibrary, PlotRoad, GeomClassLibrary, DebugTools. Goes in CLAUDE.local.md.

### Tests to run
*T-step ranges and the design file they are in.*
- 

## Bugs (open)
*Full B-items are kept here until closed (skill debugging).*
- **B001 The planner returns a route straight through obstacles.** Found 2026-12-22 (W003), cause found 2026-12-23 02:59, **repaired here 2026-12-23 03:20. Closes when VGraph's fix is released:** with VGraph_v2025_11_21 the route is still wrong.
  - **Repro:** `fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes` in mode `legacy` on its test's demo map. **Expected:** 8 route points around the obstacles. **Actual:** 2 points, a straight line through 8 obstacles.
  - **Cause, two faults together:** (1) in VGraph_v2025_11_21, `fcn_VGraph_clearAndBlockedPoints` adds -2 everywhere when start and finish share obstacle ID -1 with codes 1 and 2, so the planner finds no crossing. VGraph has fixed this; it is not released yet. (2) Here, the planner gets the points table with the start and finish rows in it, but is written for a table without them; `fcn_BoundedAStar_calculateBoundingEllipsePolytope` line 199 then uses obstacle ID -1 as an index. This is also the error in that function's own test.
  - **Evidence:** `Project_BoundedAStar\scratch\claudeRun_w008Probe.m`, scratch copy, no code changed. With both faults avoided, the two demo maps give 8 and 9 route points, as their tests expect, and cross 0 obstacles. With only fault 1 avoided, the planner stops with the index error. With only fault 2 avoided, the route is still straight.
  - **Fix (fault 2):** `fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes` leaves the start and finish rows out of the table; two test scripts do the same. A leftover debug plot (figure 9999) that could take the route line is off.
  - **Both fixes together:** tested with a snapshot of VGraph's code (its commit d55aa4f, branch claude/2026-12-23-points-in-polytopes). All planner checks pass, and on 20 of 20 random maps the cost equals an independent shortest path (`scratch\claudeRun_b001Modes.m`). Three sections of the `AStarBounded` test still give errors: leftovers from the Laps library (W009).
  - **Guard:** DEMO case 10001 and TEST case 20001 (one box, known route) in both tests; TEST case 20002 (clear line) in the setup function's test.

- **B005 The 3D planner `fcn_BoundedAStar_Astar3d` cannot run.** Found 2026-12-23 03:52, **repaired on the step 0 branch 2026-12-23 04:00; closes with its merge.** Guard: BUG case 90005 in its test (a straight route, a route through one point, and no route). Seen by reading, not changed: with several goals, `cost` adds the estimate to the nearest goal, which can be wrong when that goal is not the one reached. **Repro:** `script_demo_fcn_BoundedAStar_Astar3d`, the second half of the main demo. **Expected:** a route around a moving wall. **Actual:** MATLAB cannot read the file: the `if` that starts at line 238 has no `end`. **Also, by reading:** when a goal is found, `break` (line 271) leaves only the inner loop, so the search would go on without end; the older `fcn_algorithm_Astar3d` should be compared.
- **B006 Two 3D tests fail for reasons of their own.** Found 2026-12-23. Not repaired. (1) `script_test_fcn_BoundedAStar_Astar3d` gives 3D obstacles to VGraph's 2D visibility function, which stops with an error. (2) `script_test_fcn_Visibility_3dGraphGlobal` stops on purpose at line 42 with the message that not all vertices see each other when they should.

## Rules learned (to place into the kit)
*`L### (<who>, YYYY-MM-DD HH:MM) "<their words>" → proposed layer: global / skill / project`*
- 

## Item notes
*Longer records of cards, by ID, when a card would grow too long.*

### W009: state of step 0, 2026-12-23 04:00
All 25 function test scripts of `Functions/` and its `To…` folders (the animation test is left out: it writes a GIF), run hidden from a snapshot with VGraph's fixed code (`scratch\claudeRun_w009CheckPart1.m` to `Part3.m`, run at the same time): **283 sections pass, 2 do not** (B006). After the first group of repairs it was 275 and 10.

Repaired on the branch, each with a test that has a known answer:
- The straight planner: a GeomClass function that is no longer on the path, replaced by `fcn_Path_findSensorHitOnWall`.
- **B002:** the mode `through or around` always stopped with an error.
- **B003:** `fcn_BoundedAStar_checkReachability` stopped with an error when called with only its 3 required inputs, as nearly every script does.
- **B004:** `fcn_BoundedAStar_generateCostGraph` refused points with 4 columns, which its own help allows.
- Ten scripts and one medial-axis function that called missing names. The medial-axis planner now runs its interface script.
- **B005:** the 3D planner could not be read by MATLAB.
- The main demo's path list. Its 2D and 3D planning demos both run (04:00). The whole main demo, with its installer, was not run.

**The 15 exploratory scripts** (04:13): current names; the start and finish rows left out of the points table where the script adds them itself; `fcn_MapGen_polytopesShrinkFromEdges` became `fcn_MapGen_polytopesShrinkToGapSize`. Run in snapshots with long loops shortened (`scratch\claudeRun_w009Explore.m`). They have no known answers: "runs" means only that no error came.
- Run to their end: `script_Path_Planning_testing`, `script_test_alternate_path_generation`, `script_test_polytope_canyon_corridor_width_incentive_weighting`, `script_test_voronoi_planning_hill`. Also `script_animate_dilation_replan` and `script_test_polytope_canyon`, but only with map files that moved to the MapGen library put where they look for them.

**What stops the others (W013):**
- `script_test_polytope_canyon_replan` (line 265) and `..._replan_with_dilation` (line 535): too few points for an outline in the result plots. Probably caused by the check's shortened loops; not tested with full loops. Both planned routes before that. The second also reads the statistics field `linear_density_mean`, which no longer exists, and the first needs the moved maps.
- `script_test_concave_visibility_and_planning` (line 122) and `script_test_vgraph_compression` (line 60): MapGen now refuses concave obstacles unless told to accept them.
- `script_test_voronoi_compare_vgraph_corridor_width` (line 148): old way of calling the MapGen plot function.
- `script_generate_through_at_vertices_data` (line 73): index error inside `fcn_BoundedAStar_polytopePointsInPolytopes`; probably the old `A.x, A.y` form of start and finish.
- `script_planning_performed_at_multiple_costs` (line 205): nothing to sort; its `try` hides the first error, so its repaired line is not proven.
- `script_test_linear_occupancy` (line 70): uses a variable that is never set.
- `script_test_voronoi_planning`: `fcn_MapGen_loadTestMap` (MapGen library) stops on map 6 when its second input is given.
- `script_planning_performed_on_drawn_map`: calls `script_ui_manuallyDefineMapLayers`, which exists nowhere. Not changed.

The repaired lines of `script_test_vgraph_compression` and `script_test_voronoi_planning` were not reached either.

### W003: baseline of the test suite, 2026-12-22 23:23
Run hidden in `Project_BoundedAStar\scratch\w003_copy\BoundedAStar`, code as in commit 406ef29, MATLAB R2025b, with DebugTools_2026_12_14, MapGenClass_v2025_11_21, VGraph_v2025_11_21, PathClass_v2026_06_01, PlotRoad_v2026_12_20, GeometryClass_v2026_06_01 (326.7 MB on disk). Failures are recorded, not fixed (D006).

| Suite | Test scripts | Sections | Pass | Fail | Error |
|---|---|---|---|---|---|
| Before the rename | 2 | 24 | 19 | 1 | 4 |
| After the rename | 3 | 34 | 28 | 2 | 4 |

The sections that do not pass; the first five are the same before and after:

| Test script (`script_test_fcn_BoundedAStar_…`) | Section | Result | Reason |
|---|---|---|---|
| `AStarBounded` | DEMO: plan a path through a specified field of obstacles | Fail | line 96: the route does not have the expected length (9); path cost 1, the straight start-to-goal distance |
| `AStarBounded` | Basic example, no figure | Error | line 154: `fcn_INTERNAL_loadExampleData` does not exist |
| `AStarBounded` | Basic fast mode | Error | line 204: the same |
| `AStarBounded` | Compare speeds | Error | line 255: the same |
| `calculateBoundingEllipsePolytope` | DEMO: find bounding box | Error | line 199 of the function: array indices must be positive integers |
| `AStarBoundedSetupForTiledPolytopes` (only after the rename) | DEMO: plan a path through a specified field of obstacles | Fail | line 75: the route does not have the expected length (8); path cost 100, the straight start-to-goal distance |

- **No section that checks a result passes.** Every section with an `assert` is in the table above; the passing sections only print, open an empty figure, or hold comments. (the three test scripts, read)
- **The setup function's route goes straight through obstacles.** In mode `legacy`, which should go around them, the returned route is only the start and the goal, and that line crosses 8 of the 100 obstacles. (`scratch\claudeRun_w003Probe.m`)
- Cause found on 2026-12-23: see B001, under Bugs.
- The check "1 m-file in root folder" fails both times: 2 were found.

## Finished (newest first)
- 2026-12-23 W011 VGraph's request REQ_VGraph_W016 answered (receipt in VGraph's mailbox).
- 2026-12-23 W005 All five sibling repos have answered; Greedy came last. The answers are in the move plan, section 4.9.
- 2026-12-23 W010 VGraph told, by REQ_BoundedAStar_W010, that its fix and the B001 repair work together. Its release is still to come (B001 stays open until then).
- 2026-12-23 W008 VGraph's requests REQ_VGraph_W009 and REQ_VGraph_W014 answered (receipts in VGraph's mailbox); the check found the cause of B001.
- 2026-12-23 W007 Answers sent to VGraph and HighSpeedSteadyState, to questions in their receipts (REQ_BoundedAStar_W007; no reply needed).
- 2026-12-23 W006 AStar's request REQ_AStar_W001 answered: all four helper functions its planner lacks have versions here or in VGraph (receipt in AStar's mailbox).
- 2026-12-20 Project set up from Claude_BrennanStarterKit (core, matlab).
