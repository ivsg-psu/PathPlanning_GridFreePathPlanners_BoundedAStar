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
