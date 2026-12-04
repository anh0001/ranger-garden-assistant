# G0b: pre-stated record of the second gate (R033)

**Status: approved by the user on 2026-12-04, with the decisions listed in the last
section. No G0b episode has been run.** Written 2026-12-04, before any G0b episode. Its
checksum is in `G0B_PRESTATED.sha256`, and both are committed before the first episode.

G0 (`G0_PRESTATED.md`, checksum `f565f192...`) was run on 2026-12-03 and **failed** on
both MPC routes. That stays as it is: its note, results and verdicts are not changed, and
G0b does not replace its verdict. G0b asks the same question of the withdrawal as it is
built now: can it be carried out above the unchanged MPC, in Gazebo? Go / no-go,
simulation only. As G0, it does not test the monitor's decision (the request is
scripted), the second delivery after a withdrawal, a withdrawal that starts inside the
margin band, or the transit.

## What changed since G0, and why it is a new gate and not a re-run

The user's decision of 2026-12-04, after the diagnosis of G0's records
(`EXPERIMENT_PLAN.md`, items 30 and 31; code at commits `7ec9793` and `334f923`):

1. **A time budget per leg** replaces the 15 s for the whole withdrawal: HAND_BACK 7.0 s,
   CARRY 5.0 s, BASE_BACK the time of its planned route (per leg of the route: the turn
   at 0.15 rad/s, the length at 0.078 m/s, and 3.0 s), at most 20.0 s.
2. **The leg back** plans its route once and ends within 0.02 m and 0.02 rad of the
   pre-standoff (before: the grasp's 5 mm and 0.005 rad).
3. **The slide's target** leads the measured tool by 0.02 m, outside the MPC's 0.015 m
   tolerance (before: it began under the tool, and at REACHED the MPC did not move for
   the first 0.5 s).
4. **One route.** `pause_retarget_resume` is removed: it added its own 0.2 s pause to
   the latency and could not meet its own restore check.
5. **Condition 33 is replaced.** It ends `no_standoff` under rule 2 in every stage, so
   three of G0's twelve withdrawals could never have a request (an error in G0's design).

What is honest to say about these changes:

- They were made knowing G0's numbers. The budgets 7.0 and 5.0 s were chosen knowing
  that HAND_BACK took 4.9 to 5.2 s and CARRY 2.0 to 3.1 s in G0; the 3.0 s per route leg
  and the 20.0 s cap were chosen knowing episode 8. The speeds in BASE_BACK's budget are
  the code's constants (the gate's 0.26 m/s and 0.5 rad/s at the governor's lowest
  scale, 0.3), not fitted.
- Conditions 32, 20, 24 and 0 informed the changes. Two of G0b's four conditions (32,
  20) are among them; two (8, 29) have never been played under the monitor.
- The cause of the standstill in G0's episode 1 is **not confirmed**. One recording on
  condition 12 did not reproduce it (BASE_BACK 3.4 s); it showed the wheels taking about
  0.7 s to re-steer at each switch between turning and translating. Change 2 removes
  the alternation at the tolerance; whether that was the cause, G0b's episode 1 shows.
- **BASE_BACK's budget against G0's episode 8** (from G0's records, no new episode).
  Its route was about 0.42 m to the via-point and 0.17 m on to the pre-standoff, with
  turns of about 1 degree: `base_back_budget` gives about 13.7 s (7.6 s of travel at
  0.078 m/s, 0.1 s of turning, 3.0 s for each of the two legs). In G0 the base spent
  7.1 s and, after the cancel, 4.5 s in BASE_BACK there, 11.6 s in all, at the grasp's
  tolerances and with a restart; it cruised at 0.078 m/s (the median of the moving
  samples), as the budget assumes. With the new tolerances the two dry episodes spent
  0.6 s per leg beyond the travel time. So the expectation for episode 8 is about 9 s
  against 13.7 s. With 2.0 s per leg (the first draft) the budget would have been
  11.7 s, within 0.1 s of G0's own figure; the user chose 3.0 s (decision 5 below).
- The latency criterion is **not** changed (1.0 s, 10 mm, the first sample), though
  G0's one miss (1.02 s) is inside the 0.05 s between two samples.

## What runs

`run_handover_batch.py --set g0b --rule-version 2 --mechanism P-M --seed 0`. One route.
`m_park` is 0, `scan_check` is `enforce`, `use_nav` is false. Results go to
`~/.ros/handover_results/stage4_g0b`, with the commit, `git status` and the diff of the
uncommitted launch files beside them. Judged by
`tools/judge_handover_g0.py --note g0b`, written and unit-tested before this note's
approval (commits `7ec9793`, `334f923`); its default mode still prints G0's two `judgement.txt` byte for byte.

The request is scripted through `poll_script` exactly as in G0: the measured `valid` is
held true from the delivery answer on and set false at the scripted time; `recoverable`
and `pre_free` stay as measured in the 12 withdrawals. The 16 scripts are G0's own,
unchanged, in the same places.

| Episode | Condition (baseline table) | Request | Split |
|---|---|---|---|
| 0 | 32: facing 0, left hand, turns 0.8 rad | early | check |
| 1 | 32 | middle, from a governor pause | fit |
| 2 | 32 | late | fit |
| 3 | 8: facing 30, left hand, static | early | fit |
| 4 | 8 | middle | fit |
| 5 | 8 | late | check |
| 6 | 20: facing 60, right hand, static | early | fit |
| 7 | 20 | middle, from a governor pause | check |
| 8 | 20 | late | fit |
| 9 | 29: facing 90, right hand, static | early | fit |
| 10 | 29 | middle | check |
| 11 | 29 | late | fit |
| 12 | 0: facing 0, left hand, static | request at 3.0 s; cancel in HAND_BACK | interruption |
| 13 | 0 | request at 3.0 s; cancel in BASE_BACK | interruption |
| 14 | 0 | request at 3.0 s; cancel asked during CARRY | interruption |
| 15 | 0 | request at 3.0 s; recovery late in ABORT_WAIT | interruption |

- **early**, **middle**, **late**, **from a governor pause** and the four holds of the
  interruption checks are G0's: 1.0 s and 3.0 s after the delivery answer; 0.3 s after
  the reach ended; the governor requests scale 0 from 2.0 s; holds HAND_BACK 1.0 to
  3.0 s (12), BASE_BACK 1.0 to 3.0 s (13), CARRY 0.5 to 4.5 s (14), BASE_BACK 1.0 to
  5.0 s (15).
- **Why these conditions.** Each of 32, 8, 20 and 29 ended `handover` in 3 of 3 of
  Stage 0.5's Gazebo runs under rule 2 (`stage0_5/v2_r0`, `v2_r1`, `v2_r2`), so each
  reaches an offer. 32 is the only condition with a turn that does. They cover the
  facings 0, 30, 60 and 90 and both hands. Condition 0 is kept for the interruption
  checks, which G0 met on both routes: the same four checks on the same condition show
  whether the changes broke them.
- Condition 12 is not used: the dry episodes and the recording ran on it.
- **A via-point, declared now.** In G0, episode 8 (condition 20, late) retreated by a
  route with a via-point on both runs. It is expected to do so again. The judge's note
  and the driver's log (`withdraw to the pre-standoff: N leg(s), budget B s`) are
  reported per episode. If none of the 12 retreats by a route of two or more legs, the
  verdict stands and the report says that a via-point retreat was **not tested**.
- The fit is on the 8 episodes marked fit, the check on the 4 marked check, as in G0.

## Where the numbers come from

As in G0: per episode the row of `episodes.csv` and its line of
`episodes.withdrawal.jsonl` (the driver's events, and from 1.0 s before the first event
on, 20 samples per second of the ground truth, the MPC's state and the two scales).

## Acceptance of the 12 withdrawals

All four in 12 of 12.

1. **Latency.** Unchanged: the first sample whose tool is at least 0.01 m further from
   the person (planar) than at the request comes within 1.0 s of the `request` event.
2. **Completion, per leg.** `returned`, with one request (no cancel, no second attempt)
   and the legs in order; and from its `leg_start` to its `leg_end`, HAND_BACK takes at
   most 7.0 s, CARRY at most 5.0 s and BASE_BACK at most 20.0 s. The contract holds
   BASE_BACK to the budget of its own route, which is at most 20.0 s: a leg past it is
   cancelled, and a cancel fails this condition. The time from the request to
   `returned` is reported and not gated.
3. **Clearance.** Unchanged: the footprint's smallest ground-truth clearance from the
   request to `returned` is at least 0.17 m and at most 0.05 m under the value at the
   request.
4. **Hard layer.** `safety_stops` 0 and the four violation columns 0 (the whole
   episode, as in G0; what a stop before the request leads to is under "Pass, fail");
   from the request to `returned` no sample has a scale at the MPC more
   than 0.001 above the largest requested scale of the 0.2 s before it.

For the two pause episodes, also, unchanged: the scale at the MPC is 0 at the request,
and the requested scale is above 0 within 0.2 s of the first `leg_start`.

`dc_G0b_max` is the largest of `max(0, c_request - c_min)` over the 12.

An early or middle episode whose reach ends before its scripted time is judged all the
same and reported as "late by timing". An episode in which no request comes fails.

**A simulator that does not come up (new, for approval).** A row `bringup_failed` in
every attempt means Gazebo or the controllers did not start; the baseline did not run.
That episode alone is run once more (`--only`), and this is reported with both logs. A
second `bringup_failed` fails the episode. No other outcome is run again.

## Acceptance of the 4 interruption checks

Unchanged from G0, word for word in the judge: 12, the tool stays within 0.01 m from
0.5 s after the cancel to the next `leg_start`, then `returned`; 13, the base under
0.005 m/s over the same span, the second request starts at BASE_BACK, `returned`; 14, no
cancel before CARRY's `leg_end`, one within 0.2 s after it, conditions 3 and 4 from the
request to `returned`; 15, the second request starts at BASE_BACK with no second
HAND_BACK or CARRY, `returned`. In all four `safety_stops` 0 and the violation columns
0. The budgets hold per leg of each request (the state machine's own).

## Pass, fail, and where it stops

**Pass:** all 12 and all 4. `dc_G0b_max` and the fit go on to R010a.
**Fail:** anything else. Nothing is tuned and re-run to pass. No criterion, budget,
tolerance, condition, script or split is changed after the first G0b episode.

- **Hard failure:** in any of the 16 episodes a hard-layer stop, a violation column
  above 0, a clearance under 0.17 m or more than 0.05 m under the request's, a scale at
  the MPC above the requested one, a withdrawal that does not return with one request
  and each leg inside its budget, or an interruption check not met.
  **The scripted withdrawal above the unchanged MPC stops here.** There is no third
  gate for this mechanism: no further budget, tolerance or condition is proposed for
  it. What is left is the user's choice between (a) keeping Stage 4's claims kinematic
  only, stated as such, with Block 4 (the transfer) struck, and (b) a different
  mechanism, which is a new proposal with its own review.
- **Stop-before-request failure (the user's decision 6).** A hard-layer stop fails the
  gate wherever it comes. But when every hard-layer stop of an episode came before that
  episode's first `request` event, and nothing else in the 16 episodes is missed but
  the latency, G0b is reported as **failed** without the mechanism being closed: the
  numbers go to the user, who decides, and nothing is re-run before that. "Before the
  request" is read from the record: the recorder keeps the time of every OK to STOP
  edge of `handover_safety` over the whole episode, and each must be more than 0.1 s
  before the request; or the episode ended `stopped` with no event of the withdrawal
  at all. A stop from the request on (during the withdrawal, or after `returned`), a
  record without the stops' times, a violation column above 0, or any other outcome
  without a request is a hard failure as above.
- **Latency-only failure:** conditions 2, 3 and 4 hold in 12 of 12, the four
  interruption checks hold, and only the latency is missed. G0b is reported as
  **failed**; the numbers go to the user; nothing is re-run or re-measured with another
  threshold before the user's decision.

## Calibration (R010a), fixed here as in G0

The kinematic withdrawal is fitted on the 8 fit episodes and checked on the 4 check
episodes: completion agrees in 4 of 4; latency within 0.25 s; duration (request to
`returned`) within the larger of 20 % and 1.0 s; smallest footprint clearance within
0.03 m. A failed check stops the kinematic claims until the model is corrected.

## Where the built driver differs from the proposal's text

G0's four points stand (the length of HAND_BACK; its end within 0.02 m; only `off` and
`P-M` in Gazebo; only offer deliveries). Added by the changes above:

5. **The proposal's 15 s for the withdrawal** is now a budget per leg; a withdrawal may
   take up to 32 s in all (7 + 5 + 20) and still be accepted. A late request by a route
   with a via-point took 19.6 s in G0 with a second attempt.
6. **Where BASE_BACK ends.** Within 0.02 m and 0.02 rad of the pre-standoff, not at it.
   The next reach starts from there (kinematic only so far); 0.02 rad moves a corner of
   the footprint by 9 mm.

## What the dry check on condition 12 showed (not G0b data)

Two episodes at commit `7ec9793`, under a rule written before them
(`EXPERIMENT_PLAN.md`, item 31): only a bug may be fixed after them, and nothing of this
note is changed because of their numbers. Data: `~/.ros/handover_results/stage4_dry4`.

| Request | MPC at the request | Latency (10 mm) | HAND_BACK | CARRY | BASE_BACK (its budget) | Request to RETURNED | Tool went on by | Footprint clearance, request to smallest |
|---|---|---|---|---|---|---|---|---|
| middle (3.0 s) | TRACKING | 0.65 s | 4.32 s | 2.58 s | 2.07 s (3.5 s) | 9.0 s | 17 mm | 0.666 to 0.660 m |
| late (0.3 s after the reach) | REACHED | 0.34 s | 4.26 s | 2.82 s | 2.70 s (4.1 s) | 9.8 s | 0 mm | 0.613 to 0.613 m |

Both ended `withdrawn` with one request, no hard-layer stop and the violation columns 0;
the scale at the MPC was never above the requested one (the judge's check, 0.0000).
Judged by `--note g0b`'s conditions for a withdrawal, both meet all of them. No bug was
found and nothing was changed after them.

- The late latency was 0.34 s; G0's late requests on this driver took 0.83 to 1.02 s.
  One episode: it shows the lead does what it was built for, not what G0b will measure.
- BASE_BACK took 2.1 and 2.7 s against budgets of 3.5 and 4.1 s, a margin of 1.4 s on a
  route of one leg. These ran with 2.0 s per leg; with the 3.0 s decided afterwards the
  budgets would have been 4.5 and 5.1 s. Both routes had one leg: **a via-point retreat has not been run with
  the new code.**
- A third dry episode (middle request, commit `334f923`, `stage4_dry4/middle_stop_times`)
  checked only that the recorder writes the stops' times: it does. It ended `withdrawn`
  (latency 0.52 s; HAND_BACK 4.2 s, CARRY 2.6 s, BASE_BACK 2.1 s against 4.3 s). Its
  record holds one stop at 7.5 s, during bringup, which the row does not count
  (`safety_stops` 0: the row counts stops inside the episode's window). The judge reads
  the stops' times only in an episode whose row counts a stop.
- Three episodes of one condition: they show that the changed driver runs, not that G0b
  will pass.

## The user's decisions (2026-12-04), which this note carries

Asked on the draft and answered "ok saya setuju dengan saran diatas":

1. **The interruption checks' condition: 0**, as in G0 (a regression check: the same
   scripts on the same condition). Its history under rule 2 in Stage 0.5: `handover`,
   `handover`, then `stopped` once in `v2_r2` (its re-run ended `handover`); in G0 its 8
   interruption episodes had no stop. Not chosen: condition 5.
2. **Conditions 32, 8, 20, 29**: 32 and 20 seen in G0, 8 and 29 not played under the
   monitor before. 20 keeps the declared via-point case.
3. **A simulator that does not come up** is run once more alone, as written above.
4. **The stop rule**: after a hard failure of G0b there is no third gate for this
   mechanism.
5. **BASE_BACK's margin: 3.0 s per leg of the route**, cap 20.0 s. A number chosen
   knowing G0's episode 8, fixed here.
6. **A hard-layer stop before the request** fails G0b as its own kind and does not
   close the mechanism by itself, as written under "Pass, fail". This was not in the
   first draft. It was made conditional on the judge being able to place a stop in
   time; the recorder now keeps the stops' times, and the judge and its unit tests were
   written before this approval. One objection was recorded and not followed: G0
   counted a stop over the whole episode as a hard failure, and softening its
   consequence after a failed gate may be read as loosening the gate.
