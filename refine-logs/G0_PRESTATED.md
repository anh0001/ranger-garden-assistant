# G0: pre-stated record (R006)

**Status: approved by the user on 2026-12-03, with the two kinds of failure below added at
the user's decision. No G0 episode has been run.**
Written 2026-12-03, before any G0 episode. Its checksum is in `G0_PRESTATED.sha256`, and
both are committed before the first episode. The draft's checksum was `f7fbf40f...`; the
changes since are this status, the section "Two kinds of failure", the pre-roll of the
samples, and the last section's pointer to the further dry episodes. No criterion,
threshold, trigger time, condition, split or script was changed.

G0 asks one question: can the withdrawal be carried out above the unchanged MPC, in
Gazebo? It is a go / no-go gate, simulation only. It does not test the monitor's decision
(the request is scripted), the second delivery after a withdrawal, a withdrawal that starts
inside the margin band (kinematic claim only, the user's "Opsi A"), or the transit (not
monitored, the user's decision).

## What runs

`run_handover_batch.py --set g0 --rule-version 2 --mechanism P-M --seed 0`, with
`--mpc-integration retarget_while_tracking` (R007). `pause_retarget_resume` (R008) runs
only if R007 fails, on the same 16 episodes. `m_park` is 0, `scan_check` is `enforce`,
`use_nav` is false. Results go to `~/.ros/handover_results/stage4_g0/<route>`.

The request is scripted through `poll_script`: the measured `valid` is held true from the
delivery answer on and set false at the scripted time, so the request does not come at the
person's turn in conditions 32 and 33. `recoverable` and `pre_free` stay as measured in the
12 withdrawals.

| Episode | Condition (baseline table) | Request | Split |
|---|---|---|---|
| 0 | 32: facing 0, left hand, turns 0.8 rad | early | check |
| 1 | 32 | middle, from a governor pause | fit |
| 2 | 32 | late | fit |
| 3 | 33: facing 30, right hand, turns 0.8 rad | early | fit |
| 4 | 33 | middle | fit |
| 5 | 33 | late | check |
| 6 | 20: facing 60, right hand, static | early | fit |
| 7 | 20 | middle, from a governor pause | check |
| 8 | 20 | late | fit |
| 9 | 24: facing 90, left hand, static | early | fit |
| 10 | 24 | middle | check |
| 11 | 24 | late | fit |
| 12 | 0: facing 0, left hand, static | request at 3.0 s; cancel in HAND_BACK | interruption |
| 13 | 0 | request at 3.0 s; cancel in BASE_BACK | interruption |
| 14 | 0 | request at 3.0 s; cancel asked during CARRY | interruption |
| 15 | 0 | request at 3.0 s; recovery late in ABORT_WAIT | interruption |

- **early**: 1.0 s after the delivery answer. **middle**: 3.0 s after it. **late**: 0.3 s
  after the reach ended (the MPC reported REACHED and the wait for the take began; the
  person's hand does not start toward the tool before 0.5 s after that).
- **from a governor pause**: the governor requests scale 0 from 2.0 s after the delivery
  answer; the request comes at 3.0 s; the governor's request is restored when the first
  leg starts.
- **Interruption checks**: between two times on the named leg's clock the poll is neither
  recoverable nor free of the pre-standoff, which cancels the withdrawal and pauses
  (ABORT_WAIT); when the hold ends the withdrawal is requested again. Holds: HAND_BACK 1.0
  to 3.0 s (episode 12), BASE_BACK 1.0 to 3.0 s (13), CARRY 0.5 to 4.5 s (14: CARRY takes
  about 2.5 s, so the cancellation is pending when it ends), BASE_BACK 1.0 to 5.0 s (15: a
  4 s hold against ABORT_WAIT's 5 s).
- Condition 12 is not used: the two dry episodes ran on it
  (`~/.ros/handover_results/stage4_dry`, `stage4_dry_run1_no_scale`). Their data is in
  neither the fit nor the check.
- The fit is on the 8 episodes marked fit, the check on the 4 marked check: one per
  condition, with an early, two middle (one from a pause) and a late request.

## Where the numbers come from

Per episode, the row of `episodes.csv` and its line of `episodes.withdrawal.jsonl`: the
driver's events (`request`, `leg_start`, `leg_end`, `cancel`, `pause`, `returned`,
`aborted`, times on the sim clock) and, from 1.0 s before the first event on, 20 samples
per second of
the ground truth (footprint clearance to the person, the tool's planar distance to the
person, the tool, the base speed), the MPC's state, the scale the baseline requests and
the scale `handover_safety` sends to the MPC.

## Acceptance of the 12 withdrawals

All four in 12 of 12, for one route.

1. **Latency.** The first sample whose tool is at least 0.01 m further from the person
   (planar) than at the request comes within 1.0 s of the `request` event.
2. **Completion.** `returned` comes within 15.0 s of the `request` event, with one
   request (no cancel, no second attempt) and the legs in order.
3. **Clearance.** With the footprint's ground-truth clearance: the smallest value from the
   request to `returned` is at least 0.17 m (`d_stop` 0.15 + 0.02), and it is at most
   0.05 m under the value at the request. The tool's distance (at the request, at its
   smallest) is reported and not gated.
4. **Hard layer.** The row's `safety_stops` is 0 and its four violation columns are 0 (the
   whole episode); and from the request to `returned` no sample has a scale at the MPC
   more than 0.001 above the largest requested scale of the 0.2 s before it. (The two are
   sampled at the tick, not at one instant; the window removes that.)

For the two pause episodes, also: the scale at the MPC is 0 at the request, and the
requested scale is above 0 within 0.2 s of the first `leg_start`.

`dc_G0_max` is the largest of `max(0, c_request - c_min)` over the 12, footprint clearance.

An early or middle episode whose reach ends before its scripted time has a request at
REACHED instead; it is judged all the same and reported as "late by timing". An episode in
which no request comes (the handover completes first) fails. A bringup failure or a
failure before the delivery answer is retried by the batch tool's own rule and reported.

## Acceptance of the 4 interruption checks

- **12, cancel in HAND_BACK.** From 0.5 s after the `cancel` event to the next
  `leg_start`, the tool stays within 0.01 m of where it was at 0.5 s after the cancel; the
  withdrawal then completes (`returned`).
- **13, cancel in BASE_BACK.** From 0.5 s after the `cancel` event to the next
  `leg_start`, the base speed stays under 0.005 m/s (the recorder's moving threshold); the
  second request starts at BASE_BACK; `returned`.
- **14, cancel asked during CARRY.** No `cancel` event before CARRY's `leg_end`; a
  `cancel` within 0.2 s after it; CARRY's duration and the smallest footprint clearance
  during it are recorded, and conditions 3 and 4 above hold from the request to `returned`.
- **15, recovery in ABORT_WAIT with the arm at carry.** After the cancel the second
  request starts at BASE_BACK, with no second HAND_BACK or CARRY; `returned`.

In all four: `safety_stops` 0 and the violation columns 0. The 15 s of condition 2 is per
request here (the state machine's own timeout), not for the whole episode.

## Pass and fail

**Pass:** all 12 and all 4 for `retarget_while_tracking`; else all 12 and all 4 for
`pause_retarget_resume`. The passing route becomes `mpc_integration`.
**Fail:** anything else. Nothing is tuned and re-run to pass.

### Two kinds of failure (the user's decision, 2026-12-03, before any G0 episode)

The dry episodes on condition 12 gave latencies of 0.56 to 0.89 s against the 1.0 s of
condition 1, so a miss in 12 episodes is possible; and `pause_retarget_resume` adds a 0.2 s
pause before the first target, so it is not expected to repair a latency miss. The
criterion is not changed. What happens after a failure is fixed now:

- **Hard failure:** in any of the 16 episodes a hard-layer stop, a violation column above
  0, a footprint clearance under 0.17 m or more than 0.05 m under the request's, a scale at
  the MPC above the requested one, a withdrawal not completed within 15 s, or an
  interruption check not met. The method as proposed is not implementable above the
  unchanged MPC and stops here (the proposal's reading).
- **Latency-only failure:** conditions 2, 3 and 4 hold in 12 of 12 and the four
  interruption checks hold, and only condition 1 (the latency) is missed in one or more
  episodes. G0 is reported as **failed**. The work stops and the numbers go to the user,
  who decides the next step. Nothing is re-run, re-measured with another threshold or
  tuned before that decision, and R008 does not start on its own.

A hard failure on `retarget_while_tracking` is followed by R008 as planned; a latency-only
failure is not.

## Calibration (R010a), fixed here

The kinematic withdrawal is fitted on the 8 fit episodes and checked on the 4 check
episodes: completion agrees in 4 of 4; latency within 0.25 s; duration (request to
`returned`) within the larger of 20 % and 1.0 s; smallest footprint clearance within
0.03 m. A failed check stops the kinematic claims until the model is corrected.

## Where the built driver differs from the proposal's text (for approval)

1. **The length of HAND_BACK.** The proposal: back by the retreat distance (0.15 m), "at
   most to the carry pose". Built: back by 0.15 m, at most as far as the tool has advanced
   along the approach since the delivery answer. An early request therefore has a short or
   empty HAND_BACK and the tool moves away in CARRY. Consequences: the latency of an early
   request is measured partly on CARRY's start (it may fail condition 1; that would be a
   failure of G0 as built, reported as such), and HAND_BACK's duration depends on the
   reach's progress, which the kinematic withdrawal must model (it has one fixed
   `hand_back_sec` today).
2. **The end of HAND_BACK.** The proposal: the measured tool within the MPC's reach
   tolerance (0.015 m) of the slide's end. Built: within 0.02 m, because the MPC stops
   inside its own tolerance and a test at exactly that value may never be met.
3. **Only `off` and `P-M` exist in Gazebo.** After RETURNED the episode ends with the
   outcome `withdrawn`; the forced refresh, the second delivery, the admission and the
   hand-mode protocol are kinematic only so far. G0 does not need them; the transfer (B4)
   does.
4. **Only offer deliveries** (an extended hand) are in G0. A withdrawal from a set-down
   reach has not been run, in the unit tests or in Gazebo.

## What the two dry episodes showed (condition 12, not G0 data)

Request 3 s into the reach, while TRACKING, no pause. Run 1 / run 2: request to RETURNED
10.9 s / 11.0 s (HAND_BACK 4.9 / 4.9, CARRY 2.5 / 2.5, BASE_BACK 3.5 / 3.6); tool 10 mm
further than at the request after 0.70 / 0.69 s; the tool went on by 12 mm / 11 mm before
it turned back; footprint clearance 0.680 to 0.675 m / 0.674 to 0.670 m; no hard-layer
stop, violation columns 0, outcome `withdrawn`. In run 2 the scale at the MPC was at most
0.003 above the requested scale of the same sample during the withdrawal. Two episodes of
one condition: they show that the driver runs, not that G0 will pass.

Four further dry episodes on condition 12 (an early request twice, a late request from a
pause, a cancel in HAND_BACK) ran under a rule written before them; their numbers and the
one fix they led to (the samples' pre-roll) are in `EXPERIMENT_PLAN.md`, item 29.
