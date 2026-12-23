# Work queue: BoundedAStar   (updated 2026-12-22)
Next IDs: Q011 · S001 · W004 · D004 · T001 · B001 · L001 · R001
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
*As of: 2026-12-22 22:40*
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
- **Why:** The BoundaryXP demo sets up functions that are no longer here, and the main demo still asks for a folder that no longer exists. Whether that stops the main demo has not been tested.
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
*Claude found two problems by reading `script_test_all_functions.m`; the suite has not been run. Sean said on 2026-12-22 to record them as one item and not fix them yet.*
- **Status:** Paused
- **Goal:** G2
- **What:** (1) The test for `fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes` is skipped: its file is named `script_test_fcn_BoundedAStar_AstarBoundedSetupForTiledPolytopes.m` ("Astar", not "AStar"), and the suite matches names case-sensitively (line 381). (2) The check for exactly one m-file in the root folder (line 61) should fail, because `script_demo_BoundedAStar.m` and `script_demo_BoundaryXp.m` are both there.
- **Why:** A skipped test looks like a passing suite, so the setup function could be broken without anyone seeing it.
- **How:** Run the suite once to confirm both. Then rename the test file to match the function; the second problem ends if the BoundaryXP demo leaves the root folder (W002).
- **Then:** Claude runs the full suite again and reports the results; Sean merges.
- **Next by:** Sean
- **Next:** Say when to start.
- **Sean's part:** Light: say go, then review
- **Duration:** Claude 5 min plus the suite's run time (not known), Sean 5 min (estimates)
- **Can start:** when Sean says so
- **Waits on:** Sean's go; the root-folder part also on W002
- **As of:** 2026-12-22 22:40
- **ID:** W003

## Waiting on the user
*Only what is still undecided or untested; answered items come off as soon as they are read. A BUG answer closes the test and the fix becomes a card.*
### Questions
*Self-contained: files, items, options (recommended first), what each leads to.*
- **Q002** Does this repo hold any file Claude must never open (access codes, grades, student data)? A: none, Claude deletes the "Never open" section of CLAUDE.md. B: yes, Sean names them; Claude lists them and drafts the deny rules. C: not sure yet; nothing is protected meanwhile.
- **Q003** Which units and axes should CLAUDE.md state? Most plots say km, one function says X-East and Y-North, some titles use m/s. A: km, x East, y North, third axis time in 3D. B: meters, x East, y North; the km labels become a gotcha. C: no fixed unit, whatever the map uses; x East, y North.
- **Q004** Where do the BoundaryXP functions live now (W002)? A: in their own repo (Sean names it). B: coming back here. C: dropped.
- **Q010** Which planners stay in this repo: plain A\* (`Functions/ToAstar/`), straight (`ToStraightPlanner/`), medial axis (`ToMedialPlanner/`), moving obstacles (`ToVisibility3D/`)? Not decided yet (Sean, 2026-12-22); G3 stays a draft until it is.
- **Q006** Where does Sean back up `LargeData/`? The folder does not exist yet, so this can wait until it does.
- **Q007** Which MATLAB version does this PC use, and where is it installed? Goes in CLAUDE.local.md.
- **Q008** Which related repos may Claude read on this PC, and at which full paths? Candidates: MapGenClassLibrary, VGraph, PathClassLibrary, PlotRoad, GeomClassLibrary, DebugTools. Goes in CLAUDE.local.md.

### Tests to run
*T-step ranges and the design file they are in.*
- 

## Bugs (open)
*Full B-items are kept here until closed (skill debugging).*
- 

## Rules learned (to place into the kit)
*`L### (<who>, YYYY-MM-DD HH:MM) "<their words>" → proposed layer: global / skill / project`*
- 

## Item notes
*Longer records of cards, by ID, when a card would grow too long.*

## Finished (newest first)
- 2026-12-20 Project set up from Claude_BrennanStarterKit (core, matlab).
