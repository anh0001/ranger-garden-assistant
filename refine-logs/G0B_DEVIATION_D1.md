# G0b, deviation D1: the one cell without a measurement (R035)

Written 2026-12-04, before the episode it describes. Its checksum is in
`G0B_DEVIATION_D1.sha256`; both are committed before that episode.

## What this is, and what it is not

G0b (`G0B_PRESTATED.md`, checksum `9fc91cf0...`) was run on 2026-12-04 and **failed: a
hard failure by its note**. That verdict stands and is reported as such wherever G0b is
named. Nothing here turns it into a pass, and no line of that note, its results or its
`judgement.txt` is changed.

The note's stop rule says that after a hard failure the scripted withdrawal above the
unchanged MPC stops, with no third gate. **D1 departs from that rule, once, by the user's
decision of 2026-12-04** (the transfer to Gazebo matters to the work). The reason given:
the hard failure came from episode 4 alone (condition 8, the request in the middle of the
reach), which ended in the pick, at the step "attach object", after its one retry had
been spent on a simulator that did not come up. It has no delivery answer and no event of
the withdrawal: it measured nothing of the withdrawal. The other 15 episodes meet every
condition of the note. The note had no rule for a failed pick; that gap is the author's.

An objection was made and is recorded: a stop rule that holds only when its reason is
agreed with is not a stop rule, and a reader may see a second gate whose consequence was
softened after it failed. It was not followed. **D1 is the last deviation: there is no
D2.** If D1 fails by the rule below, the mechanism stops without further discussion.

## What runs

Episode 4 of the set `g0b`, alone, with G0b's own script and settings, at the code G0b
ran on plus one commit that only lets the judge assess named episodes
(`d71a00d`; no change to the driver, the contract, the recorder or any condition):

`run_handover_batch.py --set g0b --rule-version 2 --mechanism P-M --seed 0 --only 4`

Results go to `~/.ros/handover_results/stage4_g0b_d1/run<N>`, with the commit beside
them. Judged by `judge_handover_g0.py <dir> --note g0b --only 4`: G0b's conditions for a
withdrawal, none changed (latency within 1.0 s; `returned` with one request, the legs in
order, HAND_BACK within 7.0 s, CARRY within 5.0 s, BASE_BACK within 20.0 s and its own
route budget; clearance at least 0.17 m and at most 0.05 m under the request's; no
hard-layer stop, violation columns 0, the scale at the MPC not above the requested one).

## The rule

1. **A run that does not reach the delivery is not a measurement.** That is: the run's
   last row is `bringup_failed`, or `failed` at a step of the pick ("attach object" or
   an earlier step), and the run has no record of a withdrawal event. The command is
   then run again. **At most three runs.** Each run includes the batch tool's own one
   retry. Every run and every attempt is reported.
2. **The first run with a `request` event is final.** It is judged once and not run
   again, whatever it shows.
3. **Any other end of a run is final too and fails D1**: an outcome without a request
   that is not one of the two in point 1 (`no_standoff`, `no_route`, `timeout`,
   `stopped`, `failed` at a later step, anything else).
4. **Three runs without a delivery fail D1**: the simulation cannot carry this claim.

## What follows

- **The cell meets every condition:** the scripted withdrawal has then met G0b's
  conditions in all 12 cells and the 4 interruption checks, 15 of them in G0b and one
  under D1. G0b stays **failed**; what is reported is "G0b failed by its note on an
  episode that never reached the delivery; that cell, run again under the deviation D1,
  met every condition". The work goes on to R010a (the fit uses D1's episode in the
  place of episode 4) and to the transfer. Every Gazebo claim that rests on this carries
  the deviation's name.
- **The cell misses any condition, the latency included, or D1 fails by points 3 or
  4:** the scripted withdrawal above the unchanged MPC stops. Stage 4 keeps its
  kinematic claims, stated as such, and Block 4 (the transfer) is struck. No further
  run, budget, tolerance, condition or deviation is proposed for this mechanism.
- Nothing is tuned between runs. No criterion is changed after the first run.
