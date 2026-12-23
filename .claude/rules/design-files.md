---
paths:
  - "Documents/Documentation_*.md"
---

# Design and reference files
<!-- Kit v0.9 (DRAFT), 2026-11-30. KIT-D017. Path-scoped: Claude Code loads this only when Claude opens a matching file. In the Claude app this file is not loaded automatically. DRAFT: the global CLAUDE.md keeps a one-line pointer to this file (under Files); keep or drop? -->

- **Naming:** `Documents/Documentation_<Repo>_<topic>.md` (never starting with `fcn`, which reads as code). A GUI's design file: `Documentation_<Repo>_GUIdesign_<function>.md`, detailed enough to rebuild the GUI from it.
- **Who writes where:** each side writes under a highlight: **(User to Claude)** or **(Claude to user)**.
- **Questions:** `S###` from the user, `Q###` from Claude (the project's shared counters). Replies name the ID they answer.
- **Open until answered:** when a question closes, move the question, its whole back-and-forth, and the final answer to the file's **Change log**.
- **Reply in the file when asked,** and say in the chat that Claude did.
- **Never write while the user edits:** Claude writes to a design file only after the user says `DONE EDITING <file>`. (An open editor keeps its own copy; the user's next save overwrote Claude's edits on 2026-11-24.)
- **Layout: every design file starts from `Documents/Documentation_<Repo>_template.md`:** "Review now" at the top; numbered sections in the middle, cited by number (when one moves, every citation of the numbers after it is fixed in the same edit, everywhere); then Plan, "Tests for the user", "Open questions", "Change log" (always last but Sources).
- **Tests:** only what a person must judge; anything a script can check is a code test, named in the file. Tests for a function live in that function's design file only. Every T-step carries its own exact setup commands. A finished round moves to the Change log with its results.
