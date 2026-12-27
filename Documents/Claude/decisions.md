# Decisions: BoundedAStar
<!-- Kit v0.9. Append-only: add entries at the bottom; never edit an old one. To change a decision, add a new entry that says "supersedes D###". Decisions in the words of the person who made them. -->

## Entry format

```
## D### · YYYY-MM-DD HH:MM ET · <who decided>
<What was decided.>  ← <Q-ID or S-ID it answers, if any>
Why: <reason>
Affects: <W-IDs, files, skills>
```

---

## D001 · 2026-12-20 · Sean Brennan (sbrennan@psu.edu)
Set up this repo from Claude_BrennanStarterKit with profiles core, matlab.
Why: uniform behavior across projects.
Affects: CLAUDE.md, .claude/, Documents/Claude/.

## D002 · 2026-12-22 20:46 ET · Sean Brennan (sbrennan@psu.edu)
"Q001: yes. Draft section 2 from the repo, mark each line with its source, and check the README's claims against the code. Mark units and axes as unconfirmed. Fix 3.1 and 3.2. Untrack the Word lock file (3.5) with git rm --cached. Leave 3.3 and 3.4 as they are, and record each as a W-item. Leave 1.1 to 1.4 marked "waiting on Sean", and draft 1.5 for me to confirm. Show me the drafts before you commit."  ← Q001
(What the numbers mean, from Claude's message of 5:39 PM that day: section 2 is the blanks in CLAUDE.md that Claude can draft; 3.1 the decision counter; 3.2 the handoff's "uncommitted: none"; 3.3 the README's old function names; 3.4 the BoundaryXP leftovers; 1.1 to 1.4 the Never-open list, the LargeData backup place, the MATLAB version and path, and the related-repo folders; 1.5 the goals and names.)
Why: not stated.
Affects: CLAUDE.md, CLAUDE.local.md, work_queue.md (W001, W002, Q002 to Q009), handoff.md, .gitignore's lock-file rule.

## D003 · 2026-12-22 22:40 ET · Sean Brennan (sbrennan@psu.edu)
"Q009: yes, commit with git commit -F on claude/2026-12-20-kit-add and push. No merge request yet. Q005: G1 and G2 are confirmed. Keep G3 marked as a draft; which planners stay here is not decided yet. Before the commit, record your two test-suite findings (the skipped test and the root-folder check) as one W-item. Do not fix them yet. Everything else I have not answered stays marked "waiting on Sean" or UNCONFIRMED."  ← Q005, Q009
Why: which planners stay here is not decided yet (G3); otherwise not stated.
Affects: G1, G2, G3, W003, Q010 (the open part of Q005).

## D004 · 2026-12-22 22:46 ET · Sean Brennan (sbrennan@psu.edu)
"First, the never-open answer: there are no restrictions on opening items presently in this repo. Next, go for W003 test-suite"  ← Q002
Why: not stated.
Affects: CLAUDE.md ("Never open" section removed), W003.

## D005 · 2026-12-22 22:48 ET · Sean Brennan (sbrennan@psu.edu)
"Before running the demo or the test suite, search script_demo_BoundedAStar.m and the test scripts for calls that change files in the repo (string replace over a folder, saving images over tracked files). Greedy's demo has such calls. If you find any, do not run that part; tell me what it would change. If it has already run, check git status and tell me which files changed. Do not restore anything yet."  (sent in place of an answer to Q011)
Why: another repo's demo changes files in its repo.
Affects: W003, Q011 (not answered; replaced by Q012), CLAUDE.md Gotchas.

## D006 · 2026-12-22 23:19 ET · Sean Brennan (sbrennan@psu.edu)
"Q012: yes, run W003 in the copy, including the library downloads from github.com/ivsg-psu into that copy only. Report their total size. 1. First commit your current notes with git commit -F and push. No merge request. 2. Before the first run, use which to show that a repo function and a library function both resolve inside the copy, not the real repo. 3. Run the suite before and after the rename in the copy, hidden. Report pass, fail and error for each test, both times. 4. Do not fix failures; record them as the baseline in W003. 5. Make the rename in the real repo with git mv only after I have seen the results. 6. Also tell me: how many functions are in Functions/, and how many have a test that the suite runs?"  ← Q012
Why: not stated.
Affects: W003.

## D007 · 2026-12-23 00:21 ET (when Claude read the answers) · Sean Brennan (sbrennan@psu.edu)
On Q014 (may Claude read the sibling repos?): "Please contact Kit who is coordinating activity between each of the repos."  ← Q014
On Q018 (repair broken calls before any move?): "Let's hold on this until setup of work is more clear across repos."  ← Q018, on hold
On Q013 (the rename): "Can the skipped test file be linked here for Sean to test? (the file name is cut off in the Q panel, so Sean cannot check)"  ← Q013, still open
Why: the Kit coordinates the repos; the rest is in the words above.
Affects: W003, W004, W005. The Kit's answer (2026-12-23, information from another session, not Sean's decision): each sibling's own agent checks its rows by request; this session does not read the siblings.

## D008 · 2026-12-23 03:10 ET · Sean Brennan (sbrennan@psu.edu)
Clicked: Q021 "A. Yes, B001 and step 0"; Q022 "B. Read Sean's folder"; Q013 "A. Yes, rename and push". Then gave the path of the VGraph folder (recorded in CLAUDE.local.md; read only).  ← Q021, Q022, Q013
The hold of D007 (Q018) is lifted: B001 first, then the broken calls in small tested groups, on the claude/ branch; Sean merges. No functions move between repos.
Why: not stated.
Affects: B001, W003, W009, the move plan's step 0.

## D009 · 2026-12-23 04:47 ET (when Claude recorded them) · Sean Brennan (sbrennan@psu.edu)
"Squashed and merged. Please prep for running unattended the rest of the night. Ask questions if needed, no more than 20, and be sure to ask for permission requests". Then answered twelve questions.
- Work for the night, all four: README names (W001, W012), exploratory scripts (W013), the two 3D tests (B006), tests for untested code.  ← Q023
- Exploratory scripts: "A. All that can be" (nine; the drawn-map script stays as it is).  ← Q024
- Wrong planner results may be repaired: "A. Yes, with a test" that fails first; each recorded as a bug.  ← Q025
- The whole main demo with its installer may run in a fresh scratch copy, with its downloads from github.com/ivsg-psu: "A. Yes, in the copy".  ← Q026
- Keep the PC awake: "A. Yes, tonight only".  ← Q027
- MATLAB for this PC: R2025b.  ← Q007
- Units: "C. No fixed unit": the planner uses whatever units the map has; km only where a plot or map says so; x East, y North.  ← Q003
- BoundaryXP: "A. In their own repo" (no repo name given). Claude lists the leftovers; nothing is removed before Sean has seen the list.  ← Q004
- Straight planner, medial axis, timespace: "Stage each into folders within this repo, and when ready, they will be moved into their own repo."  ← Q015
- Staging tonight: "A. Yes, sort the files" (git mv within this repo; function names do not change; all tests before and after).  ← Q028
- Shared functions: "Please use judgement. If it makes sense, the helper functions for all planners could go into their own repo. For now, please keep them in a folder while we make this decision."  ← Q019
- The 23 unreached deprecated functions: "A, but each are reviewed by Sean at end. Suggest keeping them in an Archive folder during interim."  ← Q017
Why: Sean is away for the night; otherwise in the words above.
Affects: W001, W002, W003, W004, W012, W013, B006, G3, CLAUDE.md (units), CLAUDE.local.md, the move plan.

## D010 · 2026-12-24 14:26 ET · Sean Brennan (sbrennan@psu.edu)
"A: Rename it"  ← Q029
The test of `fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath` gets its full name, 65 characters, so that the test suite finds it. MATLAB versions with the old limit of 63 characters cannot run that one test.
Why: not stated.
Affects: W003, G2.

## D011 · 2026-12-24 17:38 ET · Sean Brennan (sbrennan@psu.edu)
"Move to Archive"
The 15 deprecated functions that no current code calls since 14:56 join `Archive/`, off the path, under the terms of D009: Sean reviews each one, and nothing is deleted before that.
Why: not stated.
Affects: W004, Archive/README.md.

## D012 · 2026-12-24 21:23 ET · Sean Brennan (sbrennan@psu.edu)
"(B) but make sure to use latest AStar release"  ← Q030
W021, then W022, without stopping between them, including the download of AStar's release into the scratch copy. The latest release was AStar_2026_12_24c.
Why: not stated.
Affects: W021, W022, the move plan's step 3, the demo's library list.

## D013 · 2026-12-24 22:54 ET · Sean Brennan (sbrennan@psu.edu)
"(A) Repair them"  ← Q031
The three corridor-width scripts weigh the heuristic like the cost, so that they find the cheapest routes. Their routes differ from earlier results of the corridor-width study.
Why: not stated.
Affects: W023, B021.

## D014 · 2026-12-24 23:23 ET (when Claude recorded it) · Sean Brennan (sbrennan@psu.edu)
Clicked: Q032 "(A) Four now"; Q033 "(A) Studies folder".  ← Q032, Q033
- Four functions that stay in this repo get names in the template's style, and the folder `ToAstar` becomes `ToAStar`. The planners that will move get their final names when they move.
- The 31 research scripts move, with their code unchanged, to a new folder `Studies/`, named `script_study_<topic>`. The choice also approved a recorded exception, since the template has no such folder.
Why: not stated.
Affects: W024, Documentation_BoundedAStar_templateMigration.md. The plan's start still waits for Sean's go; the exceptions are written into style_exceptions.md when the files move.

## D015 · 2026-12-24 23:25 ET · Sean Brennan (sbrennan@psu.edu)
"Do these steps in order, then stop: 1. Main demo to the current bootstrap, dependencies.json, library list checked 2. Repair the switches, file headers, plotting calls and helper names 3. Old code off the path; missing test and test name; Laps leftovers out"
Steps 1 to 3 of the template plan; steps 4 to 7 wait for a new go.
Why: not stated.
Affects: W024, B022, B023.

## D016 · 2026-12-25 00:46 ET (when Claude recorded the click) · Sean Brennan (sbrennan@psu.edu)
Clicked (A) for all nine questions, before leaving for the night.  ← Q034 to Q042
- Q034: template steps 4 to 7 may run unattended, each tested, committed and pushed to the claude/ branch; nothing merged or deleted.
- Q035: the four names as drafted: `planPath`, `planPathThroughPolytopes`, `calculateDualPerimeters`, `findGapOfPoint`.
- Q036: the old names keep working for one release, with a warning.
- Q037: all 31 research scripts go to `Studies/`; the five meant for MECC2025 are marked there.
- Q038: `AStarWorkspace.mat` goes to `LargeData/`.
- Q039: the 27 files of BoundaryXP go to `Archive/BoundaryXP/`.
- Q040: a style exception for the 15 `fcn_MedialAxis_` and `fcn_Visibility_` functions until they move.
- Q041: the animation test is repaired (B024).
- Q042: the PC may be kept awake for this work.
Why: not stated.
Affects: W024, W002, W003, B024, style_exceptions.md.

## D017 · 2026-12-25 01:47 ET · Sean Brennan (sbrennan@psu.edu)
"Remove them"
The code in the studies that worked around MapGen's old faults. Whoever has an older MapGen release must run the main demo again first.
Why: not stated.
Affects: W014.

## D018 · 2026-12-25 02:40 ET (when Claude recorded the last click) · Sean Brennan (sbrennan@psu.edu)
Nine clicked answers in three groups.  ← Q006, Q043 to Q050
- Q043 A: the 24 unused data files go to `Archive/UnusedData/`.
- Q044 A: two studies are repaired, the one with a missing script goes to `Archive/`.
- Q006 A: no separate backup of `LargeData/`; GitHub's history is enough for its one file.
- Q045 A: the homes of the non-shared functions are approved as proposed. Each move needs its own go.
- Q046 B: the shared helper functions go into one new repo.
- Q047 A: the first move may start. Claude reads it, after Q046 B, as one request to the Kit for the new repo; Sean was told so in the chat before Q048.
- Q048 B: the repo is `PathPlanning_GridFreePathPlanners_PlannerTools`.
- Q049 A: the 51 old functions count as reviewed and stay in `Archive/` until the next release; Claude asks once before removing them.
- Q050 B: the six functions that stay here take options by name now.
- Q008 (reading other repos) withdrawn by Claude: not needed so far.
Why: not stated.
Affects: W002, W004, W016, W025, W026.

## D019 · 2026-12-26 04:06 ET · Sean Brennan (sbrennan@psu.edu)
"Please identify remaining items to get this repo in alignment with the templates (prep of demos, for example). As well, many of the "ToXXX" folders still exist - please ID items here that need to move to other repos, and where the repos exist - AStar for example - please coordinate their move. Please start all fixes in unattended mode."
How Claude read it, unattended:
- It is the go for the demos, the function template and the clean-up here, and for the move to VGraph, the one receiving repo that exists (Q045). Repos that do not exist yet wait for Sean (Q051, Q052).
- `fcn_BoundedAStar_Astar` and `..._Astar3d` stay in this repo for good (Q045), so they got their final names now: `planPathOnGraph` and `planPathOnGraph3D`, Claude's drafts of 2026-12-24. The old names work for one release. Sean has not confirmed the two names.
Why: not stated.
Affects: W027 to W031, B025, B026, Documentation_BoundedAStar_functionMoves.md, Documentation_BoundedAStar_templateMigration.md.

## D020 · 2026-12-26 05:00 ET (when Claude recorded the last click) · Sean Brennan (sbrennan@psu.edu)
Three clicked answers.  ← Q051, Q052, Q053
- Q052 "(A) Both repos": `PathPlanning_GridFreePathPlanners_MedialAxis` and `PathPlanning_GridFreePathPlanners_Timespace`. Sean makes them on GitHub.
- Q051 A: the straight planner goes to PlannerTools. This replaces the repo of its own (D009, Q045).
- Q053 A: the other university's course files leave the repo, for `LargeData/` on Sean's PC.
Why: not stated.
Affects: W031, W032, Documentation_BoundedAStar_functionMoves.md, Documentation_BoundedAStar_templateMigration.md.

## D021 · 2026-12-26 05:35 ET · Sean Brennan (sbrennan@psu.edu)
"The demos look good. Minor comment: avoid dotted lines please. After this please prepare for merge, release, then work queue updated, then handoff and shutdon"
Then clicked: Q054 "(A) Remove after release".  ← Q054
- The first release of BoundedAStar is prepared. Its name, BoundedAStar_2026_12_26, is Claude's, after the form of the other IVSG releases.
- The 51 old functions in Archive/ stay in this release and are removed in the first commit after it. This answers what Q049 left open.
Why: not stated.
Affects: T001, L002, W033, README.md, CLAUDE.md.

## D022 · 2026-12-26 21:32 ET · Sean Brennan (sbrennan@psu.edu), in the Kit's chat, as the Kit's session passed it on
"Yes, GO on BoundedAStar restart"  ← the Kit's Q352 A
- BoundedAStar moves to the release MedialAxis_2026_12_26. The go covers its download, with the lab libraries that the installer brings.
- Claude's own choices, not confirmed by Sean: (1) no old-name files for the 11 functions, which W031 had planned, because the names are the same in the library and a file here would hide it; the last copies are in `Archive/MedialPlanner/`. (2) `script_study_voronoi_planning_interface` asks for `'go around'` if the finish is in the blocked corridor, since the study looks for a way around it; with its present points the routes are the same with all three choices.
Why: not stated.
Affects: W031, dependencies.json, Archive/MedialPlanner/, Studies/script_study_voronoi_planning_interface.m.

## D023 · 2026-12-27 01:41 ET · Sean Brennan (sbrennan@psu.edu)
"Planner tools might be ready for you now. vgraph is also ready. Timespace is almost ready."
- Claude read it as the go for the moves to PlannerTools (W032) and VGraph (W030), with the download of their releases. Timespace waits for its release.
Why: not stated.
Affects: W030, W031, W032.

## D024 · 2026-12-27 02:00 ET (when Claude read the click) · Sean Brennan (sbrennan@psu.edu)
Clicked "(A) Yes, they leave".  ← Q055
- Four 3D studies (`script_study_3d_polytope`, `..._multiple`, `..._multiple_goal_sorting_heuristic`, `..._multiple_threadpulling`) leave this repo when it moves to the Timespace release. Timespace has them.
Why: not stated.
Affects: W031, Studies/.

## D025 · 2026-12-27, about 2:04 AM ET · Sean Brennan (sbrennan@psu.edu)
Clicked "(A) Yes, download it".  ← Q056
- The release Timespace_2026_12_27, through the lab's installer, which may also bring newer releases of the other lab libraries.
Why: not stated.
Affects: W031.

## D026 · 2026-12-27, about 2:04 AM ET · Sean Brennan (sbrennan@psu.edu)
Clicked "(A) Keep one more release".  ← Q057
- The eleven old names of the release BoundedAStar_2026_12_26 stay in the next one, BoundedAStar_2026_12_27, and go at the one after it, together with the eleven names of 2026-12-27.
Why: not stated; the question named time for other repos.
Affects: W034, Functions/DEPRECATED/.

## D027 · 2026-12-27, about 2:18 AM ET · Sean Brennan (sbrennan@psu.edu)
Clicked "(A) Yes, download".  ← Q058
- All libraries once more, about 380 MB, for a clean-install test before the release.
Why: not stated.
Affects: the release BoundedAStar_2026_12_27.
