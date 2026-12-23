# Design: <the GUI or topic> (template for every Documentation_BoundedAStar_*.md file)

*How every BoundedAStar design file is laid out (from the CarMesh3D template, 2026-11-25 12:16 and 12:42; Kit v0.9, KIT-D017). Copy this file to start a new one. Project-wide rules (for example a GUI rules file) live in their own file; a design file holds only what is particular to its subject.*

*Words: <optional: the project's own vocabulary rules, e.g. which terms name which layer of the design>.*

**Status:** DESIGN, BUILT or ARCHIVED, with the date and who.

## Review now

A short list of what the user should look at now, pointing to the sections below (T-steps live in "Tests for the user", questions in "Open questions"). Empty when nothing waits.

## 1. What it is for

## 2. ...

*(Numbered sections in the middle: what it does, how it works, its layout, its settings, what is built. Sections are cited by number ("section 3"); when one is added, removed or moved, every citation of the numbers after it is fixed in the same edit, in this file and in any other file or code that cites it.)*

## N. Plan

Planned current and future steps, in order, especially what comes next. Not documentation (that is in the sections above). When all are done, or finished items crowd out the plan, summarize them.

## Tests for the user

*Kept near the bottom, before "Open questions" and the "Change log", so it is easy to jump to; named, not numbered, so it never moves.*

Key:
- **Only what a person must judge:** look, feel, clarity, and other human-only checks. Anything of the form "does X show Y" or "does pressing X do Y" is a code test instead; this section names those code tests, so it is clear what is covered.
- Tests for a function live in that function's own design file only; a behavior shared by several (a shared panel, a helper) gets its own file.
- **T###.** A test step. **Every step carries its own exact setup commands, right under it** (MATLAB: beginning `close all; clear functions; clc`; the item named by its ID, never "the demo item"), even when they repeat the step before: never "same window as above". T-numbers are unique across every file and never reused; a retest of the same step is the same number with a letter (T095b).
- (The user's results are in parentheses under the step.)
- Expected outcomes are labeled (A), (B), (both) and so on, as answers are, so a review can be quick: "confirm (A)". A bug is marked **BUG**; an uncertain or unexpected outcome **???**.
- Each step is separated by a blank line, so the steps are easy to tell apart in a plain-text editor.
- A finished round (every step with a result) moves to the change log, with the results.

## Open questions

*Kept near the bottom, before the "Change log"; named, not numbered.*

Key:
- **Q###.** A question from Claude; **S###** a question from the user. Numbers run on across every file and the chat, and never wrap or repeat.
- Options are lettered, the recommended one first and marked *Recommended*.
- (Answers are in parentheses.)
- Each question is separated by a blank line.

When a question is answered, its content moves into the right section above, and a summary goes to the change log: the question, the context it came up in (development, an automated test, use), the answer, when, and by whom. This section then lists only the questions still open.

### Question list

(none)

## Change log

*Always last.* Newest last; each entry: date and time (Eastern), who, what changed, and why.

## Sources

<links and documents this design relies on>
