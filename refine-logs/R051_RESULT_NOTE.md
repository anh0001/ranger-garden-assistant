# R051: the confirmation tables, copied into the record (2026-12-08)

**This note adds no reading.** It brings into the repository the result tables that ledger
sentences 1 to 4 rest on. Nothing was played, recomputed or re-read for it. The claims ledger
(`R043_CLOSING_NOTE.md`, corrected by `R043_ADDENDUM.md`) is unchanged.

## Why

On 2026-12-08 a check of the ledger's numbers against their sources (`R052_CLAIM_REVIEW_NOTE.md`)
found that most numbers of sentences 1 to 3 were in no committed result note: the `stopped`
and violation counts, the success figures, the "5 of 5 seeds" and the three bands' values. The
two primaries (−6.9 s and −24.3 s) were already in `R042_descriptive.md`. The rest were in the
closing note, the tracker and the documents written from the ledger, and in the local result
folder and the archive (R044). A reader of the repository could not trace them to a result
table.

## What was copied

Six files, byte for byte, from the local result folder `stage4/confirmation/` into
`refine-logs/R051_confirmation_tables/`. They are the tables rendered after the confirmation's
runs (R022 to R025); `reading.md` says when and how, and the run's `commit.txt` names commit
`b7ca6a2fc71b22049c253a9afe49fcf664d3a0fb`. The table tool is
`src/ranger_sim/tools/handover_stage4_tables.py`; that these files came from it is taken from
`reading.md` and was not re-run for this note.

`reading.md` is the author's reading of the confirmation, written on 2026-12-06 before the
closing note. It is copied so that the tables come with the text that read them. It holds
statements the ledger does not make (for example on what the learned part adds beyond the
contract). **Where it and the ledger differ, the ledger governs what may be printed.** It also
lists a sixth set, C_old_trigger, whose table is not copied here.

| File here | Source in the result folder | sha256 |
|---|---|---|
| `C_tables.md` | `stage4/confirmation/C/tables.md` | `a76a23e4b05b585f9ee189f7a4a42242a2762c954ee878dc2e688efccf990a68` |
| `C_turn_tables.md` | `stage4/confirmation/C_turn/tables.md` | `63b0cd6f52cf26f005e8ea442c46837d3dcd7923f1e94804f6bce2a2a81c3ab1` |
| `C_fast_tables.md` | `stage4/confirmation/C_fast/tables.md` | `1d61d35221f81073c860bf782a3362f4ff8db6f2054cbf7b1d5657592851cbf7` |
| `C_slow_tables.md` | `stage4/confirmation/C_slow/tables.md` | `96b022213fc3866efe3e94acaf8af4b7e9baf4656d40aece85a3a4ca7da9bd30` |
| `C_slow_limit_tables.md` | `stage4/confirmation/C_slow_limit/tables.md` | `aab9a0f620f5fbe0fd5bfef468567e3b9216cfd2b0faaece7e92dbec6c1a06e9` |
| `reading.md` | `stage4/confirmation/reading.md` | `70eea5b8d6b55bfcb1b4171c50db0820beefcee5fc8f40722b7beceabf71e077` |

Each hash equals the entry for the same file in `R044_ARCHIVE_FILES.sha256` (committed with the
archive note), so the copies are the archived files. The copies were checked for personal paths
before the commit; none was found. The files are renamed only because five of them share the
name `tables.md`.

## Where the ledger's numbers stand in these files

| Ledger sentence | File | Where |
|---|---|---|
| 1 (set C) | `C_tables.md` | "The family pass rule", row `stage1`, P-A; rule 2's counts in "Runs", rows `rule2` |
| 2 (set C_turn) | `C_turn_tables.md` | the same two places |
| 3 (three bands) | `C_fast_tables.md`, `C_slow_tables.md`, `C_slow_limit_tables.md` | "The family pass rule" and the line "Robust"; "(q)" in "Runs", seeds 1 and 4 |
| 4 (P0 and the policy as it is) | `C_tables.md`, `C_turn_tables.md` | "The family pass rule", rows P0 and off; the line "A3" |

The ledger rounds two values: success on feasible −0.0141 is printed as −0.014, and +0.0332 as
+0.033. The band C_slow_limit's −3.8 is printed as −3.80.

## What this note does not do

- It does not copy the per-episode rows (`episodes.csv`); they stay in the result folder and the
  archive.
- It does not touch the transfer folder. The Part A runs R028 and R029 remain unread and the
  sealed archive remains unopened.
- It does not rebuild the tables by a new script. A member of the tribunal asked for that; it
  was not done, so that no new computation stands under the confirmatory sentences.
