# R052: an outside review of the claims ledger (2026-12-08)

A record of what was done and what the reviewer said. **It changes no claim.** The ledger
(`R043_CLOSING_NOTE.md`, corrected by `R043_ADDENDUM.md`) is unchanged; any change of wording
belongs to a later dated addendum. Nothing was played.

## What was done

1. **A mechanical check that the ledger's numbers exist in their sources** (the ARIS helper
   `evidence_check.py`; existence only, not support). 39 values of sentences 1 to 6, 10 to 13
   and 15: 35 found by the tool, 4 not found by the tool and confirmed present by hand (a
   typographic minus sign, a rounding, and two table rows the tool cannot match). No value was
   missing. Of sentence 15 the tool checked the static-person values; the positive-turn values
   of the addendum's wording (35.3, 31.2, 27.8, 33.6, 27.7 s) were found by hand in
   `R043_rechoices.md` afterwards. Sentences 7, 8 and 9 were not checked; the sources of 7 and 8 are in the transfer
   folder, which was not opened. Details: `R052_claim_review/findings.md`.
2. **A review by an outside model, by hand.** The coordinator wrote a prompt; the user pasted it
   into a model outside the project and pasted the answer back. The reviewer named itself
   `GPT-6.2`; that is its own statement and was not verified. Three rounds, one thread
   (`ea7950f82766`). The prompts and replies are in `R052_claim_review/`, copied word for word
   from the session's record.

## What the reviewer saw, and did not

It saw the ledger's sentences, the pre-stated rules as quoted in the prompt, and result tables
pasted into the prompt. It did not see the code, the notes themselves, the per-episode rows or
the repository. Its verdict is conditional on the pasted tables being accurate. **This review is
not the integrity audit of the code, the measure and the pairing, and it is not the audit of the
text that `R046_WRITING_PROTOCOL.md` requires.** Both are still to do.

## Two errors of the coordinator's in round 1

Round 1's prompt misstated two things, and the reviewer raised two "critical" objections on
them. Both were corrected in round 2 from the frozen notes, and the reviewer withdrew them.

- The prompt quoted "Counts are over all 500 episodes" as if it governed the confirmation. That
  line is the selection stage's, on set D (`R014_PRESTATED.md`). `R021_FROZEN.md` fixes C and
  C_turn at 1000 episodes each before they were played.
- The prompt gave −31.74 s as the [kin] difference. The [kin] difference is −63.479 s on 38
  pairs, and −31.74 s is its half, the bar (`R026_FOLLOWUP.md`).

Round 1 also carried only some rows of `R042_descriptive.md`. Round 3 sent the table in full
and the passage of `R042_NOTE.md` behind sentence 14.

## The verdict after three rounds

Overall: **partial, "accept with minor claim revisions"**; confidence high; no sentence "no";
no new experiment asked for. Provisional: no integrity audit has been run.

| Sentence | Verdict | The reviewer's point |
|---|---|---|
| 1, 2 | yes | keep; define the cohort (feasible hand-extends episodes both deciders delivered) beside the primary |
| 3 | yes | keep; say that "robust" is the pre-stated three-band rule; keep "(q)" visible |
| 4 | yes | keep; "the same number of violation episodes" unless the episodes are shown to be the same |
| 5 | yes | keep; add the [kin] reference, −63.479 s on 38 pairs, beside Gazebo's 36 pairs |
| 6 | partial | "the same comparison" is too strong: the means are nearly equal (−62.349 and −62.305 s); single pairs differ by −5.35 to +5.45 s |
| 7 | partial | "the only evidence that a withdrawal works" is too strong: the gate results do not show that it works; 0 false alarms from a monitor that requested nothing says nothing about its discrimination |
| 8, 9, 10, 16 | yes | keep (7 to 9 on the authors' report) |
| 11 | partial | "is about its gain in delivery time" fits C_turn (24.3 of 28.2 s), not C (6.9 of 11.8 s); say the two fall together; no cause is shown either way |
| 12 | partial | only "for the whole delivery": the share is a rounded 1.00 (27.3 of 27.5 s). The aggregation is stated in the table's header; that objection was withdrawn |
| 13 | partial | the concentration under 30 degrees is supported by the pair counts; the sentence omits the gains at 30 to 60 degrees with negative turns (−23.4 s on C, −19.0 s on C_turn) and does not say that "2.1 s worse" is C_turn's figure (C: 2.7 s) |
| 14 | partial | "not testable in this scene" is absolute: 9 of the 355 low-facing persons would stay in range if reversed, the seat position was inferred, and no collision check was made. "The design does not permit a matched assessment" is what follows |
| 15 | partial | "the same" should be "similar"; no cause either way |
| headline | partial | name rule 2 as the locked reference (the comparisons with rules 3 and 4 are extra, and favourable in the aggregate); name the cohort; restrict "never exercised" to the Gazebo transfer runs |

The reviewer's own arithmetic in round 3 (the share of the aggregate reduction that comes from
facings under 30 degrees: about 98% on C, about 83% on C_turn) was made from rounded means and
pooled pair counts. It is the reviewer's, it is approximate, and it is **not a result of this
project**; it is not to be printed without a dated post hoc note that computes it from the rows.

In the 30 to 60 negative-turn rows the reference columns against rules 3 and 4 under P-A equal
those against rule 2 as it is. The reviewer notes that the three comparisons are therefore not
three independent confirmations there. Why the three references coincide in those rows was not
examined.

## Files

`R052_claim_review/`: `round1_prompt.txt`, `round1_reply.txt`, `round2_prompt.txt`,
`round2_reply.txt`, `round3_prompt.txt`, `round3_reply.txt`, `CLAIMS_FROM_RESULTS.md` (the
skill's verdict file, written after round 2 and extended after round 3), `findings.md` (the
check of step 1 and the run record). Hashes: `R052_CLAIM_REVIEW.sha256`.

## What follows, in the order the tribunal gave

1. One dated ledger addendum with the wording changes (the user's decision).
2. The integrity audit of the code, the measure and the pairing.
3. The text, once the user has named its auditor.
