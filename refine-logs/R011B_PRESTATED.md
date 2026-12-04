# R011b: the withdrawal's own part, corrected and checked on new Gazebo cells

Written 2026-12-04, before any episode of the new cells and any kinematic counterpart
of them, and after the corrected form was fitted and scored on the 24 development runs
(below). Its checksum is in `R011B_PRESTATED.sha256`; both are committed, with the
parameter file, before the first new episode. The user's decision of 2026-12-04: "ok lakukan b yg
diperluas" (keep the park model with its stated error; check the withdrawal's own part
on conditions not used so far; latency and duration tolerances unchanged; BASE_BACK
refitted from the 24 runs; the park error and its effect on the admission written as a
limit; R011 stays reported as failed; correcting the park model is separate work).

## What stands above this note, and what this is

- **R011 failed** (`R010A_PRESTATED.md`, checksum in `R010A_PRESTATED.sha256`): 15 of
  16 criteria; episode 5's smallest clearance was off by 0.037 m against 0.03 m. That
  verdict stands and is reported wherever this check is named. G0b stays failed; the
  numbers of its episode 4 are the deviation D1's.
- **This note changes a criterion, and says so.** The absolute smallest clearance is
  no longer judged; the clearance lost between the request and `returned` is. The
  reason (plan item 35): in all 24 Gazebo runs the smallest clearance of a withdrawal
  is its clearance at the request within 0.009 m, and the clearance at the request is
  the reach's park pose, a part of the simulator fitted in Stage 0.5 with a stated
  error (mean 0.019 m, max 0.069 m; systematic by geometry, model nearer the person
  than Gazebo: facing 30 left -0.040, 60 left -0.057, 60 right -0.033 m).
- **An objection was made and is recorded:** a criterion replaced after it failed, one
  day after a stop rule was departed from (D1), reads as a rule softened once its
  result was seen; the repair that answers the failed criterion is the park model's.
  It was not followed. The park model's correction is named as separate work outside
  Stage 4, with a gate of its own, and is not promised.
- **The limit that goes with every kinematic clearance of Stage 4:** an absolute
  clearance during a reach or a withdrawal carries the park model's error, up to
  0.07 m with the model nearer the person (facing 30 and 60) and up to 0.011 m with
  the model farther (facing 0, right hand: the new condition 4's geometry). The
  admission of the contract uses the same predicted park pose, in both simulators
  alike: where the model stands nearer it may refuse a standoff Gazebo would have kept
  clear; where it stands farther it may admit one that Gazebo parks up to 0.011 m
  nearer than predicted.

## The data so far is development data

G0b's 11 records, D1's record of episode 4 and the repetition's 12 records (24 runs)
have all been read, the 4 former check episodes included. They are development data:
the corrections below were chosen from them and the parameters are fitted on all 24.
None of them is part of the check.

## The corrections (the withdrawal's own part)

The form of `R010A_PRESTATED.md` stays (two latency classes, the slide as long as the
reach had advanced, the settling time, the carry time), with the same estimator, now
over all 24 runs: each parameter is the arithmetic mean over the runs of the cells
named for it there (moving: early, and middle without a pause; still: late, and middle
from a pause; settling: late; advance: early; carry: all).

Three corrections, all chosen knowing the 24 runs:

1. **The base's share of HAND_BACK** (`hand_back_base_m`). In Gazebo the whole-body MPC
   moves the base back while the tool slides, when the request found the reach ended:
   0.07 to 0.09 m in the late cells of conditions 8, 20 and 29, and 0.00 to 0.01 m in
   condition 32's. The kinematic base stood still. Now: when the request finds the
   reach ended, the base moves towards the pre-standoff by `hand_back_base_m` (at most
   to it), evenly over HAND_BACK; otherwise it stands. The parameter is the mean of the
   base's travel during HAND_BACK (the integral of the recorded base speed) over the 8
   late runs. **Known not to hold in one of four conditions** (32); no geometry is
   modelled.
2. **When BASE_BACK starts to move** (`base_back_still_sec`). The kinematic leg stands
   0.75 s before translating (the transit legs' fitted value); in Gazebo the retreat
   moved after 0.1 to 0.5 s. The parameter is the mean time from BASE_BACK's start to
   the first sample with a base speed above 0.01 m/s, over the runs whose BASE_BACK
   travelled at least 0.02 m. It replaces the stand of the retreat's legs only.

3. **CARRY grows with the reach done** (`carry_sec`, `carry_per_progress_sec`). CARRY
   took about 2.0 s after an early request, 2.3 to 2.6 s after a middle one and 2.8 to
   3.2 s after a late one: the arm is farther from its carry pose. Now: CARRY =
   `carry_sec` + `carry_per_progress_sec` x (the share of the kinematic reach done at
   the request, pauses not counted; 1 after it ended), a least-squares line over the
   24 runs.

**What was looked at and left:** BASE_BACK's speed. It is the governor's limit in both
(0.078 m/s at scale 0.3); the kinematic leg over Gazebo's own distance takes Gazebo's
time within 0.7 s in three of G0b's four late runs and 1.1 s in the fourth (episode
5, the model shorter). The longer kinematic BASE_BACK came from points 1
and 2 and from the park pose (not corrected here). Also left: after an early request
Gazebo's BASE_BACK takes 0.0 to 1.4 s for almost no travel, the model's 0 s.

**The form on the development runs** (`fit`, at this note's commit; parameters in
`config/handover_withdrawal_fit.json`: latency 0.647 s moving, 0.429 s still; settling
0.157 s; advance 0.108 m/s; CARRY 2.085 s + 0.896 s x progress; base share 0.060 m;
BASE_BACK's stand 0.330 s). With the criteria below, **23 of the 24 runs hold every
criterion.** The one that does not: G0b's episode 3 (condition 8, early), duration
7.88 s in Gazebo against 5.25 s (tolerance 1.58 s); its HAND_BACK took 4.26 s and its
BASE_BACK 1.42 s for 0.01 m. The repetition of the same cell took 6.42 s and holds: two
runs of that cell differ by 1.46 s, more than the tolerance's floor. **So an early cell
of the check may miss the duration for a reason no parameter here describes.** That
risk is known before the run; the form is not changed for it and the pass rule is not
lowered for it.

## The new cells

Four conditions never used in Stage 4 (used: 0, 8, 12, 20, 24, 29, 32, 33), each of
which ended `handover` in 3 of 3 of Stage 0.5's Gazebo runs under rule 2 (checked in
`stage0_5/v2_r0`, `v2_r1`, `v2_r2` and their fills before this note): **4** (facing 0,
right hand), **9** (facing 30, left hand, reaction delay 2 to 4 s), **16** (facing 60,
left hand: the geometry with the largest park error), **25** (facing 90, left hand,
delay 2 to 4 s). Three are new geometries; 9 has condition 8's geometry with another
reaction delay.

12 cells, the batch tool's new set `calib`: cell `3 i + j` is condition (4, 9, 16,
25)[i] with G0's request script early, middle, late (j = 0, 1, 2); the middle requests
of conditions 4 and 16 start from the governor pause, as in G0. All 12 are check
cells; none is fitted on.

`run_handover_batch.py --set calib --rule-version 2 --mechanism P-M --seed 0 --only 0 1 2 3 4 5 6 7 8 9 10 11`

Results go to `~/.ros/handover_results/stage4_r011b`, with the commit, `git status`
and this note's checksum. The code is the commit that holds the parameter file; the
Gazebo driver differs from G0b's `047898b` only in taking the poll script's parser
from the pure module (commit `a1e9e9a`).

**A cell that does not reach the delivery is not a measurement** (its row is
`bringup_failed`, or `failed` at a step of the pick, with no withdrawal event). The
batch tool's one retry applies; cells still without a request are run again, into
`stage4_r011b/run2` and then `run3`: at most three runs per cell in all. Every attempt
is reported. The first run of a cell with a request is final and is not run again; the
tool reads, per cell, the first of the directories (in that order) whose run has a
request, and of that record the first request's measure. **A run that reaches the
delivery and ends without a request** (`handover`, `timeout`, `no_standoff`,
`no_route`, `stopped`, `failed` at a later step) is final too: the cell has no
withdrawal and fails the completion. No cell is run again for any other reason.

## The check

The kinematic counterpart is `R010A_PRESTATED.md`'s (the same condition, batch seed 0,
rule version 2, `P-M`, `m_park` 0, the cell's own poll script, the first withdrawal).
Per cell, Gazebo against the counterpart:

| Criterion | Tolerance |
|---|---|
| completion (the row `withdrawn` with `returned`; the first withdrawal ends `returned`) | equal |
| latency | 0.25 s (unchanged) |
| request to `returned` | the larger of 20 % of Gazebo's and 1.0 s (unchanged) |
| clearance lost: (clearance at the request) - (smallest from the request to the end) | 0.02 m |

The clearance lost is **a guard, not a test of the fit**: the model's loss is 0 by
construction (its base never moves towards the person in a withdrawal) and Gazebo's
was at most 0.009 m in the 24 runs; 0.02 m is about twice that. It fails only if a
withdrawal in Gazebo carries the base towards the person. The tests of the fit are the
latency and the duration.
Reported beside the criteria and not judged: the difference of the absolute smallest
clearance (against the park model's stated error), and the three legs. For an early
cell that misses the duration, the miss is also reported beside the largest difference
seen between two runs of one development cell (1.46 s). That is context only: the cell
has failed and the check is not passed.

**Pass:** every criterion in 12 of 12. **Once:** the parameter file is committed
before the first new episode; the tool writes `check.txt` and refuses to run where one
exists; no counterpart of a new cell is played before then; unit tests use made-up
records only.

## What follows

- **Pass:** the kinematic withdrawal's latency, durations, completion and clearance
  lost are calibrated against Gazebo within these tolerances. Reported with it, in the
  same place: R011 failed on the absolute clearance; this check judged the clearance
  lost instead; the limit on absolute clearances above; the corrections were chosen
  from the 24 development runs; G0b failed and D1 is named.
- **Any criterion fails in any cell, or a cell has no request after three runs:** the
  check is not passed, and, as G0b's note has it, the kinematic claims about the
  withdrawal stay stopped until the model is corrected; until then Stage 4's withdrawal
  results are Gazebo's. Nothing is refitted or re-run and no tolerance is changed after
  the check is seen; what comes next is the user's decision.

## Whose choices these are

The user's: (b) as listed at the top; and, told of the 23 of 24 and of the risk in the
early cells, to run the check as written ("jalankan", 2026-12-04). The author's, not put to the user one by one: the
four conditions, the three corrections and their forms, the 0.02 m guard, "12 of 12",
the cap of three runs per cell, and the wording of what follows.
