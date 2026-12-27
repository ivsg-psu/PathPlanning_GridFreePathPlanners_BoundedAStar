# Handoff — 2026-12-27 01:54 ET
Was doing: W030 and W032, finished: the 3D visibility functions come from VGraph (VGraph_v2026_12_26), the straight planner from PlannerTools (PlannerTools_2026_12_27). Compared, switched, tested; details in work_queue.md, Item notes. On branch claude/2026-12-26-after-release, pushed, no merge needed yet (L001: 4 commits)
Files touched (uncommitted): none after the push
Running now: nothing
Next step: when Timespace has a release (W031): install, compare old and new at every call, switch the demo, the studies and one test, archive the 7 functions, and empty Functions/ToVisibility3D/. REQ_Timespace_W003 gives the new names and what will differ. The pattern: scratch\claudeRun_w030MakeShim.m, claudeRun_w030Studies.m (states before, both, after) and claudeRun_w030Summary.m. Then G3 is reached, and Claude asks Sean about a release
In the same move, four 3D studies leave this repo (Sean, Q055, D024): list all that uses or names them first (README3D.md does)
Open questions: none
Waiting on the user: the clean-up of delete_ready.txt
Requests: REQ_BoundedAStar_W030 and W032 are Done. REQ_Timespace_W003 has its receipt (Taken: W031). REQ_BoundedAStar_W031 stays Taken by the Kit (W121) until Timespace is released
Leave alone until then: the 7 timespace functions in Functions/ToVisibility3D/ (as in commit f49ea82). They have nine known faults, repaired in Timespace, not here
Gotchas found this session: relay files of fcn_Visibility_3dGraphGlobal and ..._3dGraphAddPoints reorder the inputs, since VGraph's order differs. MATLAB sessions from before this change have old folders on their path; run the main demo again. Keep scratch\w024_final_2026_12_27_014211 (the newest libraries, and the repo as it was before this move), w024_fresh_2026_12_26_213643, w026_plannertools and w014_explore_2026-12-24_212557049
Commit message ready: none
Context not carried over: none
