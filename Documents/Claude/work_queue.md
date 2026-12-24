# Work queue: BoundedAStar   (updated 2026-12-23)
Next IDs: Q029 · S001 · W017 · D010 · T001 · B015 · L001 · R001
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
*As of: 2026-12-23 05:33*
*One card per open W- or T-item, ranked in the user's order (#1 first). Status is Now, Waiting, Paused, Blocked or Someday; Next by is the user's first name, Claude, or a repo. Fields and rules: skill session-handoff, cards.md.*

### #1 Sean has a plan for moving the supporting functions to the repos of their methods
*The Kit asked for this plan (request REQ__Kit_W097). Sean answered its questions on 2026-12-23 (D009); the functions are now sorted into staging folders in this repo. Nothing has moved to another repo.*
- **Status:** Waiting
- **Goal:** request from _Kit; also G3 (draft)
- **What:** `Documents/Documentation_BoundedAStar_functionMoves.md`, with the generated map beside it.
- **Why:** Many functions here serve other planning methods; moving them without a plan would break their callers.
- **How:** Section 6 says what each staged method still lacks; section 5 has Claude's advice on the shared functions (no new repo yet).
- **Then:** Claude reports Done to the Kit. Moves come later, each on Sean's go.
- **Next by:** Sean
- **Next:** Look at sections 4, 5 and 6; say whether the shared functions follow Claude's advice.
- **Sean's part:** Light: one review
- **Duration:** Sean 20 min (estimate)
- **Can start:** now
- **Waits on:** Sean's review
- **As of:** 2026-12-23 05:28
- **ID:** W004

### #2 Nothing left over from BoundaryXP is here by accident
*Sean, 2026-12-23: BoundaryXP lives in its own repo. Claude has listed what is left here; nothing is removed.*
- **Status:** Waiting
- **Goal:** G3 (draft)
- **What:** The file list is under Item notes, W002: 27 files that belong to BoundaryXP, and 24 that nothing here uses.
- **Why:** The BoundaryXP demo sets up functions that are no longer here, and its place in the root folder makes the test suite's check fail (W003).
- **How:** Sean marks the list; Claude removes only those files, in a commit Sean reviews. First someone checks that the BoundaryXP repo has them.
- **Then:** The root folder holds one demo again.
- **Next by:** Sean
- **Next:** Mark the list: remove, keep, or ask BoundaryXP first.
- **Sean's part:** Light: one look at the list
- **Duration:** Sean 5 min, Claude 5 min (estimates)
- **Can start:** now
- **Waits on:** Sean's choice
- **As of:** 2026-12-23 05:28
- **ID:** W002

### #3 The test suite runs every test it should, and its root-folder check passes
*The skipped test was renamed and runs. Since 2026-12-23 the suite also finds the tests of the three functions that moved back to `Functions/`. The root-folder check is left.*
- **Status:** Blocked
- **Goal:** G2
- **What:** The check for exactly one m-file in the root folder fails while `script_demo_BoundaryXp.m` is there. Also, the test of `calculateBoundingEllipseMinPerimPath` has a shortened name (MATLAB's old limit of 63 characters), so the suite does not match it to its function.
- **Why:** A test that is skipped looks like a test that passes.
- **How:** The first ends with W002. For the second: teach the suite the shortened name, or shorten the function's name; to be proposed.
- **Then:** Claude runs the full suite in a scratch copy and reports.
- **Next by:** Sean
- **Next:** Settle W002.
- **Sean's part:** Light: none beyond W002
- **Duration:** Claude 5 min (estimate)
- **Can start:** when W002 is settled
- **Waits on:** W002
- **As of:** 2026-12-23 05:28
- **ID:** W003

### #4 MapGen repairs three small faults that stop scripts here
*Found while repairing the exploratory scripts. Request REQ_BoundedAStar_W014 is in MapGen's mailbox.*
- **Status:** Blocked
- **Goal:** G2
- **What:** Waiting on MapGenClassLibrary: a renamed statistics field, map files that are found only from MapGen's own folder, and map 6 with a boundary.
- **Why:** `script_planning_performed_at_multiple_costs` and `script_test_linear_occupancy` stop until the first is fixed. With patched copies both run.
- **How:** MapGen's session answers in a receipt; the fix comes in a release.
- **Then:** Claude removes the workarounds here (search for `startFolder` in `Functions/`).
- **Next by:** MapGenClassLibrary
- **Next:** Take the request.
- **Sean's part:** Unattended
- **Duration:** Claude 5 min after the release (estimate)
- **Can start:** after MapGen's release
- **Waits on:** MapGenClassLibrary
- **As of:** 2026-12-23 05:28
- **ID:** W014

### #5 The last exploratory scripts run, or are retired
*Seen while trying the scripts that were not on Sean's list of 2026-12-23. None was changed.*
- **Status:** Someday
- **Goal:** G2
- **What:** Four scripts stop with an error, one asks a question that a hidden run cannot answer, and two gave no result yet. List under Item notes, W013.
- **Why:** They hold research examples, but no test uses them.
- **How:** Sean says which to keep; Claude repairs those.
- **Then:** The kept ones run from start to end.
- **Next by:** Sean
- **Next:** Say whether these are worth repairing.
- **Sean's part:** Light: one choice
- **Duration:** Claude 20 min (estimate)
- **Can start:** when Sean says so
- **Waits on:** Sean's choice
- **As of:** 2026-12-23 05:28
- **ID:** W016

## Waiting on the user
*Only what is still undecided or untested; answered items come off as soon as they are read. A BUG answer closes the test and the fix becomes a card.*
### Questions
*Self-contained: files, items, options (recommended first), what each leads to.*
- **Q006** Where does Sean back up `LargeData/`? The folder does not exist yet, so this can wait until it does.
- **Q008** Which related repos may Claude read on this PC, and at which full paths? Candidates: MapGenClassLibrary, PathClassLibrary, PlotRoad, GeomClassLibrary, DebugTools. Goes in CLAUDE.local.md. Not needed so far: the installed releases in the scratch copy were enough.

### Reviews
- `Archive/README.md`: 23 old functions, one row each, for Sean's review (Q017, D009). Nothing is deleted before that.

### Tests to run
*T-step ranges and the design file they are in.*
- 

## Bugs (open)
*Full B-items are kept here until closed (skill debugging).*
- **B014 The 3D demo and five 3D scripts still use the deprecated `fcn_visibility_graph_3d_global`, which has the fault of B013.** Found 2026-12-23 21:15 (`Project_BoundedAStar\scratch\claudeRun_b013Timing.m`): the edge in through a corner is there. By reading, it also has B008. Not repaired; Sean decides. **Likely fix:** let the six scripts call `fcn_Visibility_3dGraphGlobal`; the inputs are the same. The demo's obstacle is a wall without an inside, so its route should not change; to be checked.
- **B013 `fcn_Visibility_3dGraphGlobal` could let an edge into an obstacle through a corner, and stopped on some times.** Found 2026-12-23 06:05, while repairing B012, **closed 2026-12-23 21:41, merged as d736cd9.** Both 3D functions now share one check, `fcn_Visibility_3dEdgesThroughObstacles`, which has its own test (also moving and concave obstacles). **Guard:** BUG case 90013, which failed with the old code. **Same answers otherwise:** on three maps of up to 252 points, old and new graphs are equal edge for edge. **Speed:** 1.7 s instead of 3.6 s for 252 points. Two 3D scripts and several tests call this function; the 3D demo and the other 3D scripts call its deprecated older copy, `fcn_visibility_graph_3d_global` (B014). **Repro:** `Project_BoundedAStar\scratch\claudeRun_b012Global.m`, a standing box from (40,40) to (60,60). (1) Edge from (20,20) at time 0 to (60,60) at time 10, which meets the corner at exactly time 5, a time step. **Expected:** no edge. **Actual:** an edge. (2) A start at time 1.3, between the time steps, on the corner. **Expected:** a graph. **Actual:** an error at line 339. **Cause:** it tested only the middle of an edge, and found an obstacle only at times that are on its own grid.
- **B012 `fcn_Visibility_3dGraphAddPoints` could let an edge pass through an obstacle.** Found 2026-12-23 05:24, **closed 2026-12-23 21:41, merged as d736cd9.** The obstacles are a new optional last input. Older calls still work, but they stay unsafe and show a warning. **Guard:** TEST case 20001 and BUG case 90012 in its test; both failed with the old function. **Independent check:** 9,212 edges of points at random places and times on four maps, none unsafe, none wrongly blocked (`scratch\claudeRun_b012Independent.m`).
- (B006 to B011 closed 2026-12-23 05:33, merged as 928ae33; see Item notes.)

## Rules learned (to place into the kit)
*`L### (<who>, YYYY-MM-DD HH:MM) "<their words>" → proposed layer: global / skill / project`*
- 

## Item notes
*Longer records of cards, by ID, when a card would grow too long.*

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

Seen, not changed:
- With several goals, `Astar3d` takes the first goal it can reach, which need not be the best one. (read) README3D.md describes the phantom goal as the way around this.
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
- **Not changed (Q024):** `script_planning_performed_on_drawn_map` calls `script_ui_manuallyDefineMapLayers`, which exists nowhere.

**Not on Sean's list, only tried (W016), nothing changed:**
- Run: `script_test_3d_intersection_checking_multiple_facets`, `script_test_3d_rectangle`, `script_test_3d_polytope_multiple`, `script_test_voronoi_planning_alt_paths`, `script_test_voronoi_planning_alt_paths_from_node`.
- `script_test_3d_polytope`: asks whether to replace an existing GIF, which a hidden run cannot answer.
- `script_test_potential_field_hybrid` (line 110) and `..._small` (line 83): an old way of calling the 3D planner, without cost graph and heuristic.
- `script_test_voronoi_planning_alt_paths_local` (line 45): gives the planner several start points at once.
- `script_basic_map_gen_and_path_planning_starting_in_obstacle` (line 15): the map's stretch in the wrong place, as in the two basic scripts.
- `script_test_3d_polytope_multiple_goal_sorting_heuristic` and `..._threadpulling`: no result; the first ran for more than 5 minutes.

### W003: baseline of the test suite, 2026-12-22 23:23
Run hidden in `Project_BoundedAStar\scratch\w003_copy\BoundedAStar`, code as in commit 406ef29, MATLAB R2025b, with DebugTools_2026_12_14, MapGenClass_v2025_11_21, VGraph_v2025_11_21, PathClass_v2026_06_01, PlotRoad_v2026_12_20, GeometryClass_v2026_06_01 (326.7 MB on disk). Failures are recorded, not fixed (D006).

| Suite | Test scripts | Sections | Pass | Fail | Error |
|---|---|---|---|---|---|
| Before the rename | 2 | 24 | 19 | 1 | 4 |
| After the rename | 3 | 34 | 28 | 2 | 4 |

The sections that did not pass, and why, are in this file's version of commit c178482. All of them are repaired since (B001, W009).

## Finished (newest first)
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
