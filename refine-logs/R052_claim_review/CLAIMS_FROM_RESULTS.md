verdict: partial

# Claims from results — Stage 4 claims ledger (2026-12-08)

Provisional: no integrity audit has been run (`EXPERIMENT_AUDIT.json` absent).

- Reviewer route: manual (chosen by the user). Reviewer model as self-reported: `GPT-6.2`.
  Executor: `claude-fable-5-2`. Thread `ea7950f82766`, three rounds (this file was written
  after round 2; round 3 is the last section and supersedes what it contradicts above).
- Subject: the 16 sentences of the ledger in `refine-logs/R043_CLOSING_NOTE.md` as corrected by
  `refine-logs/R043_ADDENDUM.md`, and the intended headline.
- The reviewer saw the tables pasted into the prompt, not the code, the notes or the raw rows.

## Normalized fields (ledger as a whole)

- claim_supported: **partial** ("accept with minor claim revisions"; no sentence received "no")
- confidence: high, conditional on the supplied tables being accurate
- what_results_support: the frozen `stage1` policy meets the family pass rule on C and C_turn and
  the three-band rule, five of five seeds [kin]; the contract is not shown to be needed; one
  policy seed under P-AM meets the pre-stated Gazebo transfer rule; the monitor requested nothing.
- what_results_dont_support: better angular placement apart from a shorter delivery; any benefit
  of the contract; any working monitor, withdrawal or recovery; transfer of the selected method
  (P-A); anything about people, comfort or a physical robot; statistical significance.
- missing_evidence: an integrity audit of the code, the measure and the pairing; the 38 [kin]
  against 36 [gz] pairs behind the transfer rule are not said in the ledger. (After round 2 the
  list also held the aggregation of the "share outside" and the subgroup sizes behind
  "concentrated"; round 3 resolved both.)
- next_experiments_needed: none. Every remaining point is wording or documentation.

## Per sentence

| # | Verdict | The reviewer's point |
|---|---|---|
| 1, 2 | yes | keep; define the common-delivery cohort beside the primary |
| 3 | yes | keep; say "robust" is the pre-stated three-band rule; keep "(q)" visible |
| 4 | yes | keep; "the same number of violation episodes" unless the episodes are shown identical |
| 5 | yes | keep; add that the [kin] reference is −63.479 s on 38 pairs and Gazebo has 36 |
| 6 | partial | "the same comparison" is too strong: nearly identical in the mean (−62.349 and −62.305 s); single pairs differ by −5.35 to +5.45 s |
| 7 | partial | "the only evidence that a withdrawal works" is too strong: the gate results do not show it works; 0 false alarms from a monitor that never requested says nothing about discrimination |
| 8, 9, 10, 16 | yes | keep (7 to 9 rest on the authors' report; their sources were not pre-checked) |
| 11 | partial | "is about its gain in delivery time" fits C_turn (24.3 of 28.2 s), not C (6.9 of 11.8 s); say the two fall together and the primary cannot be read apart from the duration |
| 12 | partial | "for the whole delivery" is a rounded 1.00 (27.3 of 27.5 s); state how the share is aggregated |
| 13 | partial | "concentrated" needs subgroup sizes; "between 60 and 90 there is no gain" was shown for negative turns only |
| 14 | partial | "not testable in this scene" was not shown to the reviewer; "cannot be determined from the tested configurations" is what follows |
| 15 | partial | "the same" → "descriptively similar"; no cause either way |
| headline | partial → yes with three changes | name rule 2 as the locked reference (rules 3 and 4 are extra comparisons); name the common-delivery cohort; restrict "never exercised" to the Gazebo transfer runs |

## Round 1 objections withdrawn in round 2

Two "critical" objections of round 1 came from errors in the executor's prompt, not from the
ledger, and the reviewer withdrew them: (a) "500 episodes" is the selection stage's count on set
D (`R014_PRESTATED.md`); `R021_FROZEN.md` fixes C and C_turn at 1000 before they were played.
(b) The [kin] difference is −63.479 s and the bar is its half, −31.74 s (`R026_FOLLOWUP.md`); the
prompt had given −31.74 s as the full difference.

## Limits of this review after round 2 (the executor's note; answered by round 3 below)

The prompt carried a selection of the R042 rows, so three of the "partial" verdicts were given on
less than the record holds:

- Sentence 14: `R042_NOTE.md` gives the reason the reversed turn cannot be played in this scene.
  The reviewer was not sent it.
- Sentence 13: `R042_descriptive.md` has the pairs per seed for every cell, and the 60 to 90 band
  for no turn, positive and negative turns (differences +0.3 to +2.4 s). The reviewer saw the
  negative-turn rows only.
- Not sent, and relevant to "concentrated at initial facings under 30 degrees": the 30 to 60
  band with negative turns shows −23.4 s on C (9 pairs per seed) and −19.0 s on C_turn (43 pairs
  per seed) against rule 2 as it is. Whether sentence 13 stands with these rows is not judged here.

No routing was taken: no experiment, no edit of the ledger or of any checksummed note. Any change
of wording is for a new dated note, on the user's decision.

## Round 3 (2026-12-08): the full R042 table and the record behind sentence 14

The reviewer was sent `R042_descriptive.md`'s rows in full and the passage of `R042_NOTE.md` on
the turn's side. Overall verdict unchanged: partial, "accept with minor claim revisions".
Sentences 11 to 14 stay partial, each on wording alone:

- 11: unchanged. In the low-facing positive-turn cells the two reductions are nearly equal
  (−59.6 and −59.2 s on C; −48.3 and −48.3 s on C_turn); no cause is shown.
- 12: the aggregation objection is withdrawn (the header states it). Only "for the whole
  delivery" remains (a rounded 1.00).
- 13: the concentration under 30 degrees is supported with the pair counts. To add: gains at 30
  to 60 degrees with negative turns (−23.4 s on C, −19.0 s on C_turn); "2.1 s worse than rules
  3 and 4" is C_turn's figure, C's is 2.7 s; at 60 to 90 degrees no reported cell shows a gain
  against any reference (now seen for every turn, not only negative).
- 14: "not testable in this scene" is too absolute (9 of 355 stay in range; seat position
  inferred; no collision check). Supported: not tested, and the design does not permit a
  matched assessment.

This file was moved from the project root to `refine-logs/R052_claim_review/` when the record
was committed. Summary and limits: `refine-logs/R052_CLAIM_REVIEW_NOTE.md`.
