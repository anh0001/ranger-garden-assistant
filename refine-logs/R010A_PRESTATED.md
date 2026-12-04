# R010a: the kinematic withdrawal's form, its fit and its check; and a repetition as spread data

Written 2026-12-04, before any fit, any kinematic counterpart of a gate episode and any
episode of the repetition. Its checksum is in `R010A_PRESTATED.sha256`; both are
committed before the first of these. The user's decision of 2026-12-04: "ok do the
recommended plan" (form first, one repetition as spread data, the fit tool, the check
residuals once).

## What stands above this note

- G0b (`G0B_PRESTATED.md`, checksum `9fc91cf0...`) **failed: a hard failure by its
  note**, on an episode that never reached the delivery. That cell, run again under the
  deviation D1 (`G0B_DEVIATION_D1.md`, checksum `4f4bfa7f...`), met every condition.
  Every number below that comes from episode 4 is D1's and is named so.
- G0b's note fixed the calibration: fit on 8 episodes, check on 4; completion agrees in
  4 of 4; latency within 0.25 s; duration (request to `returned`) within the larger of
  20 % and 1.0 s; smallest footprint clearance within 0.03 m; a failed check stops the
  kinematic claims until the model is corrected. Nothing of that is changed here.

## What has already been seen (an admission)

The split into fit and check was fixed before G0b ran, but **all 12 records were read
when G0b and D1 were judged and reported**, the 4 check episodes included: their
latency, the three legs' durations, the time to `returned` and the smallest clearance.
The check is therefore not blind. What this note can still fix, and does: the form of
the model, the parameters, the estimator, the records used, how the kinematic
counterpart is played, and what follows from the result, all before any parameter is
computed and before any kinematic counterpart exists. Two things in the form below were
chosen knowing the numbers, and are named where they appear: the two latency classes,
and the slide's length for an early request.

## The form (from the driver's mechanics)

Constants taken from the code, not fitted: retreat distance `D` = 0.15 m and retreat
speed `v` = 0.03 m/s (`config/handover.yaml`), the slide's lead 0.02 m
(`HAND_BACK_LEAD_M`) and its end tolerance 0.02 m (so the slide's commanded travel is
`min(D, a) - 0.04` m, where `a` is what the reach had advanced), `RETREAT_TOLERANCES`,
the governor's scale, `base_back_budget`.

Five parameters, each an arithmetic mean over the fit episodes named for it:

1. **Latency, two classes.** `latency_moving_sec`: the request finds the reach in
   motion (the tool must stop and turn back). `latency_still_sec`: the request finds the
   tool at rest, that is after the reach ended or under a governor pause. The class of a
   fit record is read from its script: the request on the `reached` clock, or under the
   scripted pause, is *still*; otherwise *moving*. Fit: moving from episodes 3, 6, 9 and
   D1's episode 4; still from 1, 2, 8, 11. *Chosen knowing the numbers*: late requests
   read faster in G0b's report. The mechanical reason stands by itself (a moving tool
   decelerates first), and a single constant would be the alternative; the two-class
   form is the one fixed here and no other is tried.
2. **HAND_BACK's duration** = latency of the class + slide time + `hand_back_settle_sec`.
   Slide time = `max(0, min(D, a) - 0.04) / v`. `hand_back_settle_sec` is one constant;
   it absorbs the end's settling and the centimetre of travel already inside the
   measured latency, so it may be negative. Fit from the late fit episodes 2, 8, 11
   (the reach has ended; `a >= D` is assumed there): mean of (HAND_BACK duration - the
   episode's class latency parameter - `(D - 0.04) / v`).
3. **What the reach had advanced, `a`.** The kinematic reach has no tool profile. Named
   assumption: the tool advances along the approach at a constant rate from the delivery
   answer, `a = advance_rate_mps x (time in motion since the delivery answer)`; time
   under a pause does not count; after the reach ended `a >= D`. *Chosen knowing the
   numbers*: early requests had a shorter HAND_BACK in G0b's report, which the driver's
   cap (`_hand_back_distance`) explains. Fit from the early fit episodes 3, 6, 9: each
   gives `a_i = (HAND_BACK duration - latency_moving_sec - hand_back_settle_sec) x v +
   0.04`, and `advance_rate_mps` = mean(`a_i`) / 1.0 s. If an `a_i` is not below `D`,
   that is reported and the assumption is marked as not supported by that episode.
   The middle fit episodes (1 and D1's 4) are not used for parameters 2 and 3; their
   residuals are reported as the fit's own.
4. **CARRY's duration**: one constant `carry_sec`, mean over the 8 fit episodes. The
   joint-space distance to the carry pose is not modelled.
5. **BASE_BACK**: no parameter. The kinematic scripted legs to the pre-standoff as
   built (`ScriptedLeg`, `RETREAT_TOLERANCES`, the governor's scale, the same route
   budget), from where the kinematic base stands at the request.

The fit's own residuals on its 8 episodes are reported; they decide nothing.

## Records

- G0b: for each episode the record of the attempt that gave its row
  (`~/.ros/handover_results/stage4_g0b/episodes.withdrawal.jsonl`; attempt 1 for
  episodes 10 and 11, attempt 0 otherwise). Episode 4: D1's run 2
  (`stage4_g0b_d1/run2`). One request per record; the measures of that request.
- Fit: 1, 2, 3, 4 (D1), 6, 8, 9, 11. Check: 0, 5, 7, 10. As in G0b's note.

## The kinematic counterpart of an episode

The kinematic episode (`handover_contract_episode.py`) of the same condition, batch
seed 0, repetition 0, rule version 2, mechanism `P-M`, `m_park` 0, playing **the
episode's own poll script** on the kinematic clocks: `delivery` starts at the delivery
answer (where the commitment is made), `reached` when the wait for the take begins;
`valid` is forced as scripted; under the scripted pause the reach is held (base and
tool) without a hard-layer stop. The latency class is the kinematic episode's own
state at the request (reach in motion or not); if it differs from the script's class
for a cell, that is reported and the kinematic state is used.

Compared quantities, Gazebo's from the record's measure, the kinematic one beside it:

| Quantity | Gazebo | Kinematic |
|---|---|---|
| completion | the row is `withdrawn` with a `returned` event | the episode ends by `returned` |
| latency | `hand_back_latency_sec` | the class's parameter (so this residual is the parameter against the check episode's measurement) |
| duration | request to `returned` | request to `returned` on the kinematic clock |
| smallest clearance | `c_min_m`, request to the end | smallest `footprint_clearance` over the ticks from the request to `returned` |

## Making "once" hold

- The tool has two modes. `fit` reads the 8 fit records only and writes a parameter
  file, which is committed. `check` takes that file, plays the 4 counterparts, writes
  `check.txt` and refuses to run where one exists.
- Unit tests use made-up records only. The plumbing is tried on fit cells. **No
  kinematic counterpart of episodes 0, 5, 7 or 10 is played before the parameter file
  is committed**, and the check is run one time.
- The result is reported as it is, each of the 16 residuals with its tolerance.

## What follows

- **All four criteria hold in 4 of 4:** the kinematic withdrawal is calibrated against
  Gazebo within the stated tolerances, on a check that was not blind (this note's
  admission goes with the claim) and on data of G0b and D1 (named with it). R011 closes;
  the transfer is next.
- **Any criterion fails in any check episode:** by G0b's note the kinematic claims about
  the withdrawal stop until the model is corrected. A corrected model cannot be checked
  on these 4 episodes again, nor on the repetition below; it needs Gazebo episodes
  under a new pre-stated note, and whether to do that is the user's decision. Nothing is
  refitted, and no tolerance or criterion is changed, after the check is seen.

## The repetition: spread data, not a gate

**Why.** The latency tolerance (0.25 s) is close to a difference seen once between two
runs of one cell. One more run of each cell shows how far two runs of the same cell
differ.

**What runs.** The 12 withdrawal cells of the set `g0b` in repetition 1 (batch seed 0,
so seed 100000: not G0b's episodes, none of which is re-run), with G0b's scripts and
settings, at code whose driver, contract and recorder are unchanged since G0b's commit
`047898b` (checked before the start and when it ends):

`run_handover_batch.py --set g0b --rule-version 2 --mechanism P-M --seed 0 --repetitions 1 --only 0 1 2 3 4 5 6 7 8 9 10 11`

Results go to `~/.ros/handover_results/stage4_spread_r1`, with the commit and
`git status` beside them.

**Rules.**

1. It is **not a gate**. It has no pass and no failure, and no verdict is drawn from
   it. G0b stays failed; D1 stays what it is.
2. It is in **neither the fit nor the check**. No parameter uses it. No kinematic
   counterpart of it is played under this note.
3. It **cannot** loosen or tighten a tolerance, rescue a missed check, stand in for a
   check episode, or serve as a second check set.
4. **A cell that does not reach the delivery is not a measurement** (the row is
   `bringup_failed`, or `failed` at a step of the pick, and there is no withdrawal
   event). The batch tool's own one retry applies. Cells still without a request are
   run once more, together; after that a cell without a request is reported as missing.
   Every attempt is reported.
5. **Everything else is reported as it is**, per cell, beside G0b's (or D1's) record of
   the same cell: latency, the three legs, request to `returned`, smallest clearance,
   and the difference of each. The judge's lines for G0b's conditions are printed per
   cell as a description. If a cell misses one of G0b's conditions, that is reported to
   the user plainly and first; it changes no earlier verdict and nothing is re-run or
   tuned because of it.
6. The check does not wait for it and does not read it.
