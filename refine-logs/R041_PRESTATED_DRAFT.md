# R041 (DRAFT, not frozen): the turn's direction, in the kinematic simulator

**Status: a draft for the user, 2026-12-08.** Nothing below is built or played. When the
user approves it (with or without changes), it is renamed `R041_PRESTATED.md`, checksummed
and committed **before** any code for it is written; the build, the wiring smoke and the
one play follow in that order. Simulation only, [kin] only: no Gazebo episode.

## What this is, and what it is not

- **A new, exploratory check of a new suspicion.** It was designed **after** Part B was
  read and after `R040_NOTE.md` showed where the policy stands. It is a falsification
  attempt: it looks for the case in which the gain should vanish.
- **It changes nothing above it.** Claim 1 (R021, on C and C_turn), Part B's readings and
  Part A's stop stay as written, whatever this reads. It is never pooled with C_turn.
- **It is outside the training law.** No negative turn from a low facing exists in
  training, D, C or C_turn, and a flipped turn can end outside the facing range of 0 to
  90 degrees. A result here says how the frozen weights behave when the person turns the
  other way; it does not say the confirmation was wrong.

## Whose choices these are

- **The user's:** to run it at all, and anything they change below.
- **The reviewers' (2026-12-08):** the suspicion; that the note names its origin; that the
  prediction and the wording are fixed first; all five seeds; rules 3 and 4 beside the
  locked rule 2; played once; both outcomes kept and reported beside Part B.
- **The author's:** the set (C_turn's own persons with the sign flipped), the three
  wordings and their numbers, the bands, the smoke.

## What was already seen (so the reader can discount it)

From `R040_NOTE.md`, all read before this draft:

- Gazebo, Part B: rule 2 stands near bearing −60 for a person facing 0, the person turns
  by +0.8 rad, rule 2 re-chooses once and pays about 113 s; the policy stands near +90,
  never re-chooses, and pays 2 to 20 s.
- [kin] C_turn, `stage1` under P-A against rule 2 as it is: −24.33 s over all pairs;
  −36.64 s on positive turns, −4.81 s on negative turns; by initial facing 0 to 30:
  −48.28 s (positive only), 30 to 60: −12.86 s (positive) and −19.05 s (negative), 60 to
  90: +2.45 s and +0.33 s.
- The sign of the turn is fixed by the initial facing in every set played so far.

**The suspicion:** the gain on turning episodes comes from persons at a low initial facing
who turn towards the side the policy already stands on. If they turn the other way, the
gain shrinks or reverses.

**The author's expectation, recorded before the play: open.** Where the policy stands
(near +90 for a low facing, rule 2 near −60) says the band under 30 degrees loses its gain
when the turn is flipped. The rows of the 30 to 60 band say the opposite for the facings
where both signs exist: negative turns keep the gain. Neither is evidence for the band
under 30 degrees, which is what this check plays.

## The set: `C_turn_flip`

C_turn's 1000 specs (seed 20261205, persons 7000000 + j: the same persons, facings, hands,
delays, turn sizes and turn times), with **the sign of each facing change reversed** and
nothing else. So every episode pairs with its C_turn episode by person.

- 587 episodes turn negative from initial facings 0 to 63 degrees (final facing down to
  about −57 degrees); 413 turn positive from 46 to 90 degrees (final facing up to about
  147 degrees).
- The final facing may leave 0 to 90 degrees. That is the point of the check and is named
  in every sentence that reports it.

## What has to be built first (sized read-only, 2026-12-08)

- `handover_turn_sets.py`: one function that returns a spec with its facing change
  negated and the set's name replaced, and the set `C_turn_flip` built on C_turn's specs
  (as the held-out sets are built on C's). Unit tests: same persons and times as C_turn,
  every change the negative of C_turn's, the stream of draws untouched.
- `run_handover_sim_batch.py` and `run_handover_stage4_grid.py` take the set's name
  through `handover_turn_sets.ALL_SETS`; a test that the set is refused without
  `--open-confirmation` (it is C_turn's persons).
- A development twin `D_flip` (D's specs, flipped) for the smoke only.
- **Not known yet:** whether the simulator, the feasibility test and the rules accept a
  facing outside 0 to 90 degrees without error. The policy's features take the facing as
  sine and cosine, so they are defined. The smoke answers this. If code beyond the above
  is needed, the build stops and comes back to the user.
- The code of R027 to R032 stays reproducible by its manifest. This build gets its own
  manifest before the play.

## The smoke (wiring only, never read for a result)

`D_flip`, 20 episodes, rule 2 as it is and `stage1` seed 0 under P-A: the runs finish, the
rows have the 56 columns, each `facing_change_deg` is the negative of D's, the persons'
seeds are D's. No primary, success or outcome count is looked at.

## What is played, once

On `C_turn_flip`, the 15 runs of R021's confirmation layout and `stage1` as it is, by the
commands of the confirmation (`run_handover_stage4_grid.py --set C_turn_flip --confirmation
stage1 0 --open-confirmation`, then `stage1_seed0..4` with `--mechanism off`):

- rule 2 as it is (the locked reference) and under P0;
- rules 2, 3 and 4 under P-A at `m_park` 0;
- `stage1` seeds 0 to 4 under P0 and under P-A at 0 (the frozen weights, by checksum);
- `stage1` seeds 0 to 4 as it is (reported only).

Played once. A run that ends in an error is repaired and the whole play repeated only if
no row of it was read; otherwise it stops and goes to the user.

## What is read

The paired primary (`delivery_outside_70_sec`, pairs both deciders delivered, feasible
hand-extends episodes) of `stage1` under P-A against rule 2 as it is, the mean of the five
seeds and each seed. C_turn's value is −24.33 s; the threshold of the family pass rule is
−2.0 s. One of three wordings, fixed here:

| wording | condition on `C_turn_flip` |
|---|---|
| "the gain does not depend on the turn's side" | mean ≤ −12.2 s (half of C_turn's) and at least 4 of 5 seeds ≤ −2.0 s |
| "the gain depends in part on the turn's side" | mean ≤ −2.0 s and at least 4 of 5 seeds ≤ −2.0 s, but mean > −12.2 s |
| "the gain depends on the turn's side" | mean > −2.0 s, or fewer than 4 seeds ≤ −2.0 s |

The same wording is read once more **for the persons with an initial facing under
30 degrees** (C_turn: −48.28 s; half is −24.1 s), where the suspicion lives.

**Enough pairs, or "not covered".** A flipped turn can make episodes infeasible or
undelivered. C_turn has 412 to 425 pairs per seed, and 165 to 177 in the band under
30 degrees. A seed with fewer than 100 pairs over the set, or fewer than 40 in the band,
does not count as holding; if two or more seeds fall short, the reading is "not covered"
and goes to the user with the pair counts and the paired delivery outcomes.

Reported beside it, with no wording attached:

- the same paired primary against rules 2, 3 and 4 under P-A (A1's layout);
- the family pass rule's quantities (`stopped`, violation episodes, success on feasible,
  deliveries) for every run, and the paired delivery outcomes, because a decider that
  delivers fewer of the hard episodes can look better on the primary;
- the bands 0 to 30, 30 to 60, 60 to 90 by the turn's sign, as in R040;
- each decider's own primary, delivery window and **share outside** (the primary divided
  by the window), overall and per band, so a shorter delivery spent wholly out of the
  limit is not read as more time in view; any sentence that reports the wording names the
  policy's share outside beside it;
- the per-person difference between C_turn and `C_turn_flip` for the policy and for
  rule 2.

A value none of this covers is a stop, reported to the user.

## What each outcome means for the paper

- **"Does not depend":** the kinematic effect size stands with one more limit removed. The
  next step is the user's choice of route, and a Gazebo reference run of rule 3 or 4 on a
  set with both turn directions becomes worth its hours (after the startup rate is
  measured under the GPU load).
- **"Depends in part" or "depends":** reported beside Part B and C_turn as a limit of the
  learned policy: its gain holds for the turn direction it was trained on. No Gazebo run
  follows. The honest routes are a methods note with the negative results as its case
  study, or a new, separately pre-stated study that draws the turn's sign in training and
  in evaluation.

## Open choices for the user

1. Run it at all, as drafted?
2. The half rule (−12.2 s) as the line between "does not depend" and "in part": it mirrors
   M7's "transfers" bar. Another line is the user's to name now, not after the play.
3. `stage1` only, as frozen. Other families (`stage1b`, `stage3_lockplace`) are not played.
