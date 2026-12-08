# Methods note: outline (working document, 2026-12-08)

Status: an outline only. No prose, no figure and no new analysis. Not checksummed; each edit is
its own commit. It is written under `R046_WRITING_PROTOCOL.md`: every number comes from the
claims ledger (`R043_CLOSING_NOTE.md` as corrected by `R043_ADDENDUM.md`), and each ledger
sentence keeps its kind. Sentence numbers below are the ledger's. Their text is in the appendix.

The section structure is the tribunal's Claim member's proposal. The format is a technical report on the repository first
(decided 2026-12-08, below); no venue's policy has been checked.

## Not to be printed (from the ledger; applies to title and abstract too)

That the contract improves or secures anything or that its benefit transfers; that the monitor
or recovery was shown; "no re-choice", "an avoided re-choice" or "better placed" as the policy's
mechanism; "beats the rules" without sentence 13; the Gazebo 62 s as an effect size; that the
gain is independent of the turn's side; any reading of the primary as comfort, visibility or
preference; "novel", "first", "safe"; any human-participant or physical-robot wording.

## Contribution, in one sentence (draft)

Under a pre-stated protocol in simulation only, a frozen learned standoff policy met the locked
primary against rule 2 (time outside the limit −24.3 s on the turning set and −6.9 s on the
mixed set, kinematic, five seeds), while the commitment contract built for it was not shown to
be needed and its monitor was never exercised.

This is the tribunal's headline with the locked primary put first. The delivery-window figures
(−28.2 s and −11.8 s, sentence 11) may stand beside it, labelled descriptive and post hoc, never
in its place. The comparison is with rule 2 only: nothing here says "the rules" (sentence 13).
The sentence does not say the protocol caught every stronger claim; the protocol has its own
disclosed exceptions (section 3). Every clause is checked against the ledger at the audit
(R046, rule 4).

## Sections

The failures are the paper's spine (sections 1, 4 and 8). The passing results are the case
study inside it.

| # | Section | Ledger sentences | Kind of what is printed | Figure |
|---|---|---|---|---|
| 1 | What was proposed and what is reported instead | 4, 8 (stated up front, no result numbers) | confirmatory (4 also amendment) | |
| 2 | Setting and scope | 14, 16; "everything is simulation with a scripted person" | limit | |
| 3 | The protocol: pre-stated notes, checksums, play-once sets, stop rules, disclosed exceptions | none; drawn from the tracker and the notes named in `README.md` | description of method | Figure 1 |
| 4 | Gates that failed, a run that stopped, a run not played, and what each removed | 7, 9, 8, 14 | confirmatory; 14 a limit | |
| 5 | What the confirmation showed | 1, 2, 3; sentence 4 in the same paragraph as 1 and 2 | confirmatory (4 also amendment) | |
| 6 | The Gazebo reproduction and its scope | 5 (with its scope), 6, 7, 10; 5 never without 6 and 10 | confirmatory (5, 7), post hoc (6, 10) | |
| 7 | What the measure measures | 11, 12, 13, 15 (corrected), 16 | post hoc, labelled descriptive; 16 a limit | Figure 2 |
| 8 | Limits and what a new study would need | 14, 16, 8; the four studies listed in the closing note's section 9 | limit; no new claim | |

Notes per section:

- **Section 3** must state the protocol's own exceptions as the notes do: the calibration check
  was not blind (`R010A_PRESTATED`), and a test incident played episode 0 of the sets before
  they were opened (`R014_PRESTATED`, `R021_FROZEN`, `R021A_AMENDMENT`). It must also say that
  the order of notes and runs rests on local commit order and checksums; the public push is
  dated 2026-12-08 and proves nothing earlier.
- **Section 4** names each gate with what it removed: G0 and G0b removed any claim that the
  withdrawal works beyond one episode under deviation D1; the failed calibration removed every
  `[kin]` claim about the withdrawal; Part A's stop (a stop rule, not a failed gate) removed any
  statement about the selected method in Gazebo; R041 was not run (`R042_NOTE.md`), which
  leaves the turn's side untested (sentence 14).
- **Section 7** needs the closing note's section 3 and the addendum's section 1 re-read by
  whoever writes it: the policy re-chooses on set C; for a static person its window is
  unchanged, with a positive turn it is longer; the cause is not known.

## Figures (to be drawn under R046, rule 2; nothing drawn yet)

- **Figure 1, the protocol as a timeline.** Each pre-stated note, gate and reading in order,
  marked passed, failed, stopped, not exercised or not run: G0, G0b, D1, the calibration and
  its correction, selection on D, the freeze, C and C_turn and the bands, Part A's stop, Part B,
  R041 not run. Source: the tracker and the closing note's section 1 as relabelled by the addendum's
  section 2 (R009, R010a, R036). No result rows.
- **Figure 2, the breakdown by initial-facing band, `[kin]`, five seeds.** Time outside the
  limit beside delivery window and share outside, the policy against rules 2, 3 and 4. The
  locked primary is marked pre-stated; the rest is marked post hoc. Source:
  `R042_descriptive.md`.
- A Gazebo withdrawal may appear only as a small panel labelled "scripted, gate episode; the
  gate failed; deviation D1", never as a result. The earlier plan's "one traced row before and
  under the contract" is dropped: the contract was not shown to be needed. (This replaces
  R038's two planned figures; the tracker row is updated when the figures are drawn.)

## Citations each section needs (decides R039's open items)

Nothing here is verified by this outline. Under R046 each is checked against the publisher's
record before use, or not used.

| Section | Needs | State in `R039_CITATION_CHECK.md` |
|---|---|---|
| 2, 7, 8 | Torta et al. 2012 (the 70-degree limit's origin) | verified; describe it only as what that study tested |
| 2, 8 | work on approach direction for seated people (Dautenhahn et al. 2006; Walters et al. 2007; Koay et al. 2007; Koay et al. 2014) | three read as abstracts only (2006, both 2007; peer-review status of Koay 2007 not established); Koay 2014 in full text; say "task-dependent and unsettled", no more, and call the metric "time outside the ±70° proxy", never discomfort |
| 1, 4 | the commitment and option-termination background (Sutton, Precup and Singh 1999; Fox and Long 2003) | verified; needed only as far as section 1 describes what was proposed |
| none | shielding (Könighofer et al. 2025; Alshiekh et al. 2018) | **not used** (decided 2026-12-08): section 1 keeps no sentence on shielding, so neither is cited. To be recorded in R039's dated addendum; it returns only after the pages are checked against the publisher's record |
| 1 | Meng et al. 2024; He et al. 2022 | support the reviewer's wording only in part: rewrite the sentence down to what each supports, or strike |
| 3 | sources on pre-registration or pre-stated analysis in robotics or machine learning | **not searched yet**; the note's own framing needs them |

## Decisions (the user's, 2026-12-08, on the tribunal's recommendation)

1. Format: a technical report on the repository first. A workshop version only after a venue's
   policy has been read; none has been.
2. Section 1 keeps no sentence on shielding.
3. The audit of R046, rule 4, is done by a reviewer with no part in the drafting, given only the
   text, the ledger, its addendum and the "not to be printed" list. Its dated note is committed
   and the user reads it.
4. Order of work: R039's dated addendum (each citation the outline still uses, with the three
   approach-direction papers read in full, and Meng 2024 and He 2022 rewritten down to what
   they support); then the scripts for Figures 1 and 2; then the text.

## Appendix: the ledger sentences, as they stand

Copied from `R043_CLOSING_NOTE.md`; sentences 5 and 15 as corrected by `R043_ADDENDUM.md`. If
this copy and those notes differ, the notes are right.

1. (confirmatory, R022) On set C the frozen `stage1` policy under P-A at 0 meets the family pass
   rule against rule 2 as it is: `stopped` 0.2 against 4, violation episodes 1.2 against 6,
   primary −6.9 s, success on feasible −0.014, 5 of 5 seeds. [kin]
2. (confirmatory, R023) On set C_turn the same: `stopped` 1.0 against 13, violation episodes 4.8
   against 26, primary −24.3 s, success +0.033, 5 of 5 seeds. [kin]
3. (confirmatory, R024) The result is "robust" on the three bands C_fast, C_slow, C_slow_limit
   (primary −7.77, −4.78, −3.80 s; "(q)" on seeds 1 and 4 for the two slow bands). [kin]
4. (confirmatory, reading A3; amendment R021a; R022, R023) The commitment contract is not shown
   to be needed: the policy under P0 passes with the same violation episodes as under P-A, and
   the policy as it is passes too. [kin]
5. (confirmatory, R030 Part B; pair count corrected in R040) In Gazebo the policy under P-AM at
   0.07 improves the primary against rule 2 as it is by 62.3 s on 36 pairs, against a pre-stated
   bar of 31.74 s: "transfers in full". The Gazebo result is for one policy seed
   (`stage1_seed0`), one repetition set of 58 keys, and one turning person. [gz]
6. (post hoc, R040) The second transfer statement (against rule 2 under P-AM) is the same
   comparison: rule 2 under P-AM differs from rule 2 as it is by 0.044 s with 0 withdrawals. [gz]
7. (confirmatory, R030 Part B; R007, R008, R034, R035) The monitor was not exercised in Gazebo's
   transfer runs (0 requests, 0 false alarms); the only evidence that a withdrawal works is the
   scripted gate, which failed twice (G0, G0b) and whose one missing episode was met under
   deviation D1. [gz]
8. (confirmatory, the stop rule; R030 Part A) Nothing is stated about the selected method (P-A)
   in Gazebo: Part A stopped before reading.
9. (confirmatory, R011, R011b) No [kin] claim about the withdrawal: the calibration failed and
   its correction did not pass.
10. (post hoc, R040) The Gazebo difference is carried by one turning person: static 16 pairs
    −11.3 s, turning 20 pairs −103.2 s. [gz]
11. (post hoc, R042) The policy's gain in time outside the limit is about its gain in delivery
    time: on C_turn −24.3 s against −28.2 s; on C −6.9 s against −11.8 s. [kin]
12. (post hoc, R042) The policy's share of the delivery outside the limit is lower than rule 2's
    on C_turn (0.46 against 0.52) and higher on C (0.53 against 0.43). At initial facings under
    30 degrees with no turn it is outside the limit for the whole delivery. [kin]
13. (post hoc, R042) The gain is concentrated at initial facings under 30 degrees. Between 30
    and 60 degrees with positive turns the policy is 2.1 s worse than rules 3 and 4 under P-A.
    Between 60 and 90 degrees there is no gain. [kin]
14. (limit, R042) Whether the gain depends on the turn's side at low facings is not tested and
    not testable in this scene.
15. (post hoc, R043 addendum) At initial facings under 30 degrees with a static person, the
    policy's delivered rows with one or two re-choices have the same delivery window as its rows
    with none (27.1 s and 28.0 s against 27.3 s, set C). With a positive turn its rows with one
    re-choice are longer: 35.3 s against 27.5 s on C, and 33.6 s against 27.8 s on C_turn; its
    rows with two re-choices are 31.2 s and 27.7 s. [kin], five seeds pooled, no criterion.
16. (limit, R039) The 70-degree limit comes from a conversation study with 9 seated participants
    and no handover; no result here says anything about comfort, visibility or preference.
