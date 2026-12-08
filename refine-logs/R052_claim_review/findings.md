# Findings

## 2026-12-08 — /result-to-claim on the Stage 4 claims ledger

**First run: REVIEW_UNAVAILABLE** (superseded the same day, see the last section). The skill's reviewer route resolved to the Codex MCP
(`mcp__codex__codex`, host default; no `.aris/reviewer.json`). That tool is not installed in this
session. No other route was selected, so none was used. No judgment on whether the results
support the claims is given here; the executor does not substitute its own.

Subject: the 16 sentences of the claims ledger in `refine-logs/R043_CLOSING_NOTE.md` as corrected
by `refine-logs/R043_ADDENDUM.md`. Experiments are closed (R043); nothing was run.

### Deterministic evidence pre-check (Step 1.5; existence only, not support)

Tool: `.aris/tools/evidence_check.py`. Inputs and outputs: `.aris/claims.json`,
`.aris/claims_confirmation.json`, `.aris/evidence_precheck.json`,
`.aris/evidence_precheck_confirmation.json`. These four files are local only: `.aris/` is not
committed.

- Repository notes (R040, R042, R043 result files): 21 values, 19 verified, 2 not found by the
  tool. Both were checked by hand and are present: the bar 31.74 is written with a typographic
  minus in `R040_NOTE.md` line 71; the static-person figure is −11.265 in
  `R040_descriptive_split.md`, which the ledger rounds to −11.3.
- Local confirmation tables (`confirmation/{C,C_turn,C_fast,C_slow,C_slow_limit}/tables.md`,
  outside the repository): 18 values, 16 verified, 2 not found by the tool. Both are table rows
  (rule 2 as it is: stopped 4, violation episodes 6 on C; 13 and 26 on C_turn) and are present
  verbatim; the tool does not match strings containing table bars.
- No value of the ledger was missing from its source.

Ledger roundings against the source: success −0.014 (source −0.0141), +0.033 (0.0332), 62.3
(−62.349), −11.3 (−11.265), −103.2 (−103.216), −3.80 (−3.8).

Not checked: sentences 7 and 8 (their sources are under the transfer folder, which was not
opened for this check; R028 and R029 stay unread), sentence 9 (R011, R011b), sentences 14 and
16 (limits, no number).

### Observation

The numbers of ledger sentences 1 to 3 (the locked primary and the three bands) appear in no
committed result note. A search of `refine-logs/` for −7.77, −4.78 and 0.014 found them only in
the closing note, the tracker and the documents written from the ledger; their source is the
local `tables.md` files and the archive (R044). Sentences 11 to 13 have a
committed source (`R042_descriptive.md`), and it repeats −6.9 and −24.3.

### Routing

None taken. Integrity status: unavailable (no `EXPERIMENT_AUDIT.json`). No wiki. `CLAUDE.md`
and the checksummed notes are unchanged.

### Second run, manual review (2026-12-08)

The user chose the manual route. Reviewer model as self-reported: `GPT-6.2`; thread
`ea7950f82766`; two rounds. **Verdict: partial** ("accept with minor claim revisions"), confidence
high, no sentence "no", no new experiment needed. Sentences 1 to 5, 8, 9, 10 and 16: yes.
Sentences 6, 7, 11 to 15 and the headline: partial, all on wording. Details, the reviewer's
proposed wordings and the limits of the review are in `CLAIMS_FROM_RESULTS.md`.

Round 1 contained two errors of the executor's prompt (the 500-episode count of set D given as
the confirmation's; −31.74 s given as the full [kin] difference instead of its half). They were
corrected in round 2 from `R021_FROZEN.md` and `R026_FOLLOWUP.md`, and the reviewer withdrew the
two objections built on them.

The exchange is not stored by the review tool; it is in this session's transcript only.
Still provisional: no integrity audit. No routing taken.

### Third round and the move into the record (2026-12-08)

Round 3 sent the full R042 rows; verdict unchanged, sentences 11 to 14 partial on wording alone
(`CLAIMS_FROM_RESULTS.md`, last section). The three rounds were copied word for word from the
session's record into `refine-logs/R052_claim_review/`, and this file and
`CLAIMS_FROM_RESULTS.md` were moved there from the project root. The confirmation tables behind
sentences 1 to 3 are now in the repository (`refine-logs/R051_RESULT_NOTE.md`), which answers
the observation above.
