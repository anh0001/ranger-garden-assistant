# R042 (2026-12-08): R041 is not run; a stated limit, post hoc descriptive quantities, and a checksum addendum

Status: a dated note. Nothing was built and nothing was played for it. It reads [kin] rows
already played (R022's set C and R023's set C_turn). Part A's stopped runs (R028, R029) were
not opened. No frozen note and no checksummed note is edited by it.

User decision, 2026-12-08, after the tribunal's round on R041's draft: "ok do as recommended".
The recommendation was: do not run R041 as drafted; state the limit; restrict the claim to the
bands already played; write one descriptive note from rows already played; commit the three
working-tree files; repair the R040 checksum record with an addendum.

## 1. R041 is not run

`R041_PRESTATED_DRAFT.md` stays in the repository as a draft that was never frozen, never
built and never played. It is withdrawn for two reasons found before any play.

**The scene cannot hold the reversed turn.** In `src/ranger_sim/config/handover.yaml` the chair
does not rotate: the backrest keep-out and the armrests are fixed world rectangles, and only
the person's facing turns. The start facing 0 "faces the table", and the candidate bearings are
±60 and ±90 "because the table blocks the front". The base obstacles on the negative-y side are
the fridge and the south wall; the positive-y side has none listed. A reversed turn would end
between about −57 and 147 degrees, which is a torso turned through an armrest or the backrest.
(Read by the tribunal's Transfer member from the configuration; the seat position was inferred,
not read.)

**The in-range rows do not reach the band in question.** Counted from C_turn's 1000 played
specs (`R042_descriptive.md`, part 1), with the reversed final facing = initial facing minus
the played change:

| initial facing (deg) | played sign | persons | reversed turn ends inside 0 to 90 | ends outside |
|---|---|---|---|---|
| 0 to 30 | positive | 355 | 9 | 346 |
| 30 to 60 | positive | 225 | 123 | 102 |
| 30 to 60 | negative | 91 | 0 | 91 |
| 60 to 90 | positive | 7 | 7 | 0 |
| 60 to 90 | negative | 322 | 0 | 322 |

Of the 139 persons who would stay in range, 123 start between 30 and 60 degrees, a band where
both signs were already played. Under 30 degrees, 9 persons stay in range, below the draft's
own floor of 40 pairs. A reading of "direction alone" would have been "not covered" in the one
band where the suspicion lives.

## 2. The stated limit

In training and in sets D, C and C_turn the turn's sign is fixed by the initial facing
(`handover_env._facing_change`). A standoff chosen at a low initial facing followed by a
negative turn was never played, and it cannot be played in this scene without leaving the
chair's fixed geometry. Whether the policy's gain at low facings depends on the turn's side is
**not tested and not testable in this scene**. A test needs a scene whose chair turns with the
person or is symmetric about the person; that would be a new study with its own pre-stated
note.

Dissent recorded: one tribunal member (Transfer) would still play the flip once as a labelled
stress test outside the scene's geometry. It was not done.

## 3. Post hoc descriptive quantities

Made after the results were seen. No criterion, no wording, no verdict; none of this replaces
R021's locked primary or any reading already made. Source: `R042_descriptive.py`, output
`R042_descriptive.md` (full tables for sets C and C_turn against rule 2 as it is, rule 3 under
P-A and rule 4 under P-A). All values: `stage1` under P-A at 0, mean of five seeds, on the
pairs both deciders delivered.

Set C_turn, against rule 2 as it is:

| initial facing (deg) | sign | outside the limit, policy / rule 2 (s) | difference (s) | delivery window, policy / rule 2 (s) | difference (s) | share outside, policy / rule 2 |
|---|---|---|---|---|---|---|
| all | all | 13.1 / 37.4 | −24.3 | 28.9 / 57.1 | −28.2 | 0.46 / 0.52 |
| 0 to 30 | positive | 15.2 / 63.5 | −48.3 | 29.7 / 78.0 | −48.3 | 0.51 / 0.77 |
| 30 to 60 | positive | 7.7 / 20.5 | −12.9 | 29.2 / 45.6 | −16.4 | 0.29 / 0.32 |
| 30 to 60 | negative | 18.5 / 37.6 | −19.0 | 28.2 / 56.8 | −28.6 | 0.65 / 0.55 |
| 60 to 90 | negative | 11.9 / 11.6 | +0.3 | 27.7 / 34.7 | −7.0 | 0.43 / 0.29 |

What the tables show, as description only:

- **The gain in time outside the limit is about the size of the gain in delivery time.** On
  C_turn the difference in time outside is −24.3 s and the difference in the delivery window is
  −28.2 s. In the 0 to 30 band the two are equal (−48.3 s each).
- **The policy's share outside is lower in some cells and higher in others.** On C_turn as a
  whole it is lower (0.46 against rule 2's 0.52); on set C as a whole it is higher (0.53
  against 0.43), and it is higher in every negative-turn and no-turn cell. On C at facing 0 to 30 with no turn the
  policy is outside the limit for the whole delivery (share 1.00, 27.3 of 27.5 s) and still
  scores 11.9 s better than rule 2, because its delivery is 23.4 s shorter.
- **The 30 to 60 band does not hold against rules 3 and 4 for positive turns.** Against rule 2
  as it is the difference there is −12.9 s; against rule 3 and rule 4 under P-A it is +2.1 s
  (the policy is worse). For negative turns in that band it is −19.0 s against all three.
  R040 reported this band against rule 2 only.
- **At 60 to 90 degrees there is no gain** against any reference (+0.3 to +4.2 s), on C and on
  C_turn.

The `offer_bearing_deg` column is reported as recorded (mean absolute value); this note does
not interpret it as an angle relative to the person's facing at the release.

## 4. What may be said, and what may not

May be said, kinematic simulator only, labelled exploratory where it rests on these splits:

- On turning episodes the frozen policy spends fewer seconds outside the 70-degree limit than
  rules 2 to 4, and the difference is concentrated at initial facings under 30 degrees with
  positive turns.
- That difference is about equal to the difference in delivery time; the policy's deliveries
  are shorter.

Fixed sentences that go beside any such statement:

- At initial facings of 0 and 30 degrees the policy stands at the person's side, outside the
  limit for all or most of the delivery, and scores better by a shorter delivery.
- The primary counts seconds, so a short delivery spent wholly outside the limit scores well;
  this is a limit of the metric.
- The 70-degree limit comes from a conversation study with 9 seated participants and no
  handover (R039). No result here says anything about comfort, visibility or preference; the
  acceptability of the side pose is unknown.
- Whether the gain depends on the turn's side at low facings is not tested (section 2).

## 5. The three working-tree files

Committed alone as `337aa4f` on 2026-12-08, with no content change, after their sha256 were
checked against lines 50, 59 and 147 of `R026_FOLLOWUP_CODE.sha256` and the staged diff against
`R040_UNCOMMITTED_FILES.patch` (`ea2835d9…788a`). After the commit
`sha256sum -c refine-logs/R026_FOLLOWUP_CODE.sha256` (run from the repository root) reports no
failure. The two added tests were not run. From this commit the M7 code is reproducible from
git alone.

## 6. Addendum to R040's checksum record

`R040_NOTE.sha256` is correct in its hashes but cannot be verified with `sha256sum -c`: two
lines name files under `~/`, which the command does not expand, and those files were outside
the repository. `R040_NOTE.md` and `R040_NOTE.sha256` are left as they are. Instead:

- the script and its output are copied, byte for byte, to
  `refine-logs/R040_descriptive_split.py` and `refine-logs/R040_descriptive_split.md`;
- `R042_NOTE.sha256` lists them with the hashes `R040_NOTE.sha256` gives
  (`d42487a0…84b9` and `b8355844…8902`), together with this note's files, all by names
  relative to `refine-logs/`. Verify with `cd refine-logs && sha256sum -c R042_NOTE.sha256`.

The copied script still names its original location in its own text; it is kept unchanged so
that its hash stays the recorded one.

`R039_CITATION_CHECK.md` remains a working record (status PARTIAL): an unedited report, read in
part through a summarising tool. No citation enters paper text on its word alone.

## 7. Order from here

1. R038 (figures) and the open items of R039, when wanted.
2. No Gazebo run is planned. Before any, the startup failure rate under the GPU load is
   measured and a retry rule per key is fixed in a new pre-stated note (R040, unchanged).
3. Part A's stop stands (user decision 2026-12-08). R028/ and R029/ stay closed.
