# Round 1 Refinement

Answers `round-1-review.md` (GPT-6.2 by its own first line, 6.70, REVISE).

## Problem Anchor

Copied verbatim from round 0.

- **Bottom-line problem:** a small wheeled mobile manipulator (AgileX Ranger Mini 3.0 base,
  PiPER 6-DOF arm) must deliver an object to a seated person in a way that is measurably
  friendlier to the person than fixed rules, with the learning confined to a decision layer
  ("governor") above an unchanged whole-body MPC and Nav2, and with the hard limits enforced
  outside the learned policy.
- **Must-solve bottleneck:** the learned governor already beats the rule baselines on the
  locked human measure, but it commits to a standoff and to the reach against a snapshot of the
  person. When the person turns after that commitment, the robot ends inside the stop distance.
  Under the user's criterion ("not more stop-distance violation episodes than rule version 2 on
  the same set") the two newest policy families fail, and the evidence for and against sits on
  margins of 1 to 17 mm in a simulator whose park error against Gazebo is up to 70 mm.
- **Non-goals:** replacing the MPC or Nav2 with a learned controller; learned gripper
  trajectories; a real robot; a user study; person detection or any perception model; a
  VLM or LLM planner; a policy that chooses between handing over and setting down (the
  person's hand decides); loosening the hard limits; the pick-from-table task.
- **Constraints:** simulation only (Gazebo Fortress and the pure-Python kinematic simulator);
  one workstation (RTX 6000 Ada; training is CPU-only, five seeds side by side in about 80
  minutes); Gazebo costs about four minutes per episode; MaskablePPO with an MLP [64, 64];
  the thresholds locked by the user on 2026-11-27 and 2026-11-28 stay (primary measure
  `delivery_outside_70_sec`, minimum meaningful difference 2 s; success on feasible episodes at
  most 0.10 below rule version 2; no more `stopped` episodes than rule version 2); test sets A
  and B have been used five times; readings are written and checksummed before any run. Venue
  is not chosen by the user; a robotics venue (RA-L, ICRA or IROS class) is assumed here.
- **Success condition:** on test sets never used before, the governor (a) has no more
  `stopped` episodes and no more stop-distance violation episodes than rule version 2, (b)
  improves `delivery_outside_70_sec` by at least 2 s in the paired comparison, (c) keeps
  success on feasible episodes within 0.10, (d) stays robust on reaction delays it was not
  trained on, and (e) the same ordering is seen in Gazebo on a pre-stated batch, with the
  difference between the two simulators reported.

## Anchor Check

- **Original bottleneck:** decisions that go stale when the person turns, measured as
  stop-distance violation episodes above rule version 2's.
- **Why the revised method still addresses it:** the mechanism is the same (validity checked at
  the commitment and while it runs); the revision defines what happens when the check fails and
  when a withdrawal is no longer possible.
- **Drift the reviewer found, accepted:** round 0 left OFFER and PLACE valid together, so the
  policy still chose the delivery mode. That contradicts a non-goal. Fixed below.
- **Reviewer suggestions rejected as drift:** none. The reviewer itself listed a new RL
  algorithm, perception, a learned stop threshold and a mandatory user study as drift.

## Simplicity Check

- **Dominant contribution after revision:** one execution contract for the governor's
  long-running decisions (admission, continuation, withdrawal, abort), and the matched
  comparisons that show whether the learned gain survives it.
- **Removed or merged:** G-fresh and G-turn are one predicate evaluated at two times; the
  evaluation protocol is no longer a contribution, only infrastructure; retraining is no longer
  part of the method by default (frozen weights first).
- **Reviewer suggestions rejected as unnecessary complexity:** validating a withdrawal against
  the MPC's predicted trajectory. The kinematic simulator has no trajectory, and reading the
  MPC's horizon would be a new interface below the decision layer. Recoverability is checked
  with geometry and a measured response latency instead.
- **Why the remaining mechanism is still the smallest adequate route:** one predicate, one
  margin, one monitor with three outcomes, no new network, observation or reward term.

## Changes Made

### 1. Delivery mode is decided by the hand, never by the policy
- **Reviewer said:** G-hand leaves OFFER and PLACE valid together (localized drift).
- **Action:** the mode is a deterministic function of the measured hand and the wait, and at
  most one of OFFER and PLACE is ever valid. The protocol is rule version 2's.
- **Reasoning:** the forged idea rejected a policy that chooses the mode because it would run
  to the easier one.
- **Impact:** a third lock variant (`mode_by_hand`) that no existing run has used; existing
  weights played with it are off their training distribution. The offer rule is the user's
  open decision, so this is a recommendation.

### 2. A commitment monitor with three outcomes and a stated lifecycle
- **Reviewer said:** endpoint validity is not execution validity; the behaviour under the
  threshold and the lifecycle are unspecified.
- **Action:** `monitor_commitment() -> CONTINUE | WITHDRAW | ABORT`, with a recoverability
  check, a completion condition for the withdrawal and the three cases the reviewer asked about.
- **Impact:** the core mechanism is now one object (the commitment) with two predicates.

### 3. The withdrawal is checked in Gazebo before anything else
- **Reviewer said:** MPC target switching is unverified, and `m_park` is not a bound.
- **Action:** a go/no-go integration check (Stage G0) comes first. Read from the code on
  2026-12-02, not exercised: `whole_body_mpc.py` stores a new target at any time and makes
  REACHED be earned again (`_on_target`, lines 252 to 270; line 388). `m_park` is called a
  pre-stated parameter, not a bound.
- **Impact:** if G0 fails, the mechanism falls back to admission-only gating plus ABORT, and
  the paper's claim shrinks accordingly.

### 4. Development and confirmation are separated
- **Reviewer said:** choosing the family on sets C and C_turn makes them selection sets.
- **Action:** a development set D for every choice (family, margin); a freeze by checksum;
  sets C and C_turn opened once afterwards.

### 5. The person's turn no longer depends on the decider
- **Reviewer said:** a turn time drawn up to the reach's end differs between deciders.
- **Action:** the turn time is a presampled offset on the episode clock.

### 6. Non-delivery cannot hide behind the feasible denominator
- **Reviewer said:** a conservative gate could trade deliveries for zero violations.
- **Action:** feasibility is already geometric and decider-independent (computed from the
  episode's spec and scene by `analyze_handover_results.feasibility`); the revision says so,
  counts `aborted` and `no_standoff` as failures on feasible episodes, and adds deliveries over
  all episodes and the number of pairs behind the primary measure.

### 7. Gazebo keeps the locked reference
- **Action:** three deciders in Gazebo: rule version 2 as it is, rule version 2 with the
  contract, the policy with the contract.

### 8. The novelty claim is narrowed
- **Reviewer said:** interruption of temporally extended actions, durative-action conditions,
  shielding and reactive mobile handover exist.
- **Action:** the claim is the separation of learned preference, commitment validity and
  unchanged hard limits in a handover governor above an MPC, and the measured answer to
  whether the learned gain survives. The reviewer's six citations are unverified by the
  executor and must be checked before use.

## Revised Proposal

# Revocable commitments for a learned handover governor above a whole-body MPC

Every number is tagged **[kin]** (kinematic episode simulator) or **[gz]** (Gazebo Fortress).
No real-robot result, no safety claim, no claim about measured human comfort: the claims are
about pre-stated behavioural measures.

## Problem Anchor

As above, verbatim.

## Technical Gap

The governor's decisions run for a long time: a standoff choice for about 20 s, a reach for 5
to 11 s. Each is computed against the person's facing at one instant. In the kinematic
simulator, all 13 stop-distance violation rows of the newest policy family are a person who
turned after the standoff was chosen: 7 during the reach, 6 during the transit, after which
the policy offered from the stale standoff [kin]. The violating ticks come 7 to 11 s after the
reach begins, so the information was there. Reward changes did not remove these rows, and the
policy already observes that the facing turned.

Interrupting a long-running action is not new: options can be interrupted, durative actions
carry conditions that must hold throughout, shields filter learned actions at run time, and
reactive mobile handover systems adapt to a moving person (the reviewer's citations, to be
verified). What has not been measured is the question this proposal asks: when stale
commitments are invalidated by a deterministic layer the policy does not control, does the
learned governor's advantage on the human-oriented measures survive, and does it need
retraining?

## Method Thesis

- **Thesis:** a learned handover governor can keep its advantage over fixed decision rules
  when the person changes after the decision, if its long-running decisions are treated as
  revocable commitments: deterministic admission, continuation, withdrawal and abort
  conditions, enforced apart from the learned policy and above an unchanged whole-body
  controller and unchanged hard limits.
- **Separation of responsibilities:** the policy holds the preference (where and when); the
  commitment contract holds validity; `handover_safety` holds the hard limits. None reads or
  overrides another's job.
- **Smallest adequate intervention:** one predicate, one margin, one monitor.

## Contribution Focus

- **Dominant contribution:** the commitment contract for a learned governor above an MPC, and
  matched comparisons that attribute the effect: the same weights without and with the
  contract; rules with the contract against the policy with it; frozen weights against
  retrained ones under it; the kinematic simulator against Gazebo.
- **Supporting contribution:** none. The simulator, its fidelity gate and the pre-stated
  readings are infrastructure.
- **Non-contributions:** a new RL algorithm, a new MPC, a safety guarantee, a comfort model,
  perception, a learned speed scale, real-robot results.

## Proposed Method

### Complexity Budget

- **Frozen or reused:** the MPC, Nav2, the base gate, `handover_safety`, the route search,
  rule versions 1 to 4, the kinematic simulator, the 399-value observation, Stage 1b's reward,
  MaskablePPO and its hyperparameters, the existing policy weights.
- **New trainable components:** none by default. One retrained family only if the frozen
  weights fail the development criteria.
- **New code:** one module (`handover_commitment.py`), shared by the kinematic simulator and
  the Gazebo baseline node.
- **Not used:** an intent predictor, a recurrent policy, a violation term in the reward, a
  learned margin, the MPC's predicted trajectory.

### The commitment

A commitment is a record: `kind` (STANDOFF, OFFER or PLACE), `slot`, `park_pose`,
`facing_at_admission`, `t_admit`. `d_stop` = 0.15 m is the hard stop distance; `m_park` =
0.07 m is a pre-stated parameter (the largest park difference seen between the two simulators
in Stage 2 [kin against gz]; the park model's mean error is 0.019 m). It is not a bound.

One predicate, evaluated against the person as measured now:

```
valid(c, person) := slot_free(c.slot, person) and clearance(c.park_pose, person) >= d_stop + m_park
```

### Delivery mode protocol (decided by the hand)

At every pre-standoff decision the mode is fixed before the mask is built:

| Measured state | Mode | Valid actions |
|---|---|---|
| hand extended | handover | OFFER (if admitted), WAIT, RECHOOSE |
| hand not extended, waited under 3.0 s | none yet | WAIT, RECHOOSE |
| hand not extended, waited 3.0 s or more, table standoff exists | set-down | PLACE (if admitted), WAIT, RECHOOSE |
| hand not extended, no table standoff, waited under 12.0 s | none yet | WAIT, RECHOOSE |
| hand not extended, no table standoff, waited 12.0 s or more | handover | OFFER (if admitted) |

OFFER and PLACE are never valid together. The action indices stay, so existing weights load.
The policy still decides where (the slot) and when (how long it waits before it commits);
waiting longer can give the hand time to come out, which is timing, not a choice of mode.

### Admission (the action mask)

- STANDOFF: today's mask (a free slot with an offer fit), plus `valid`.
- OFFER and PLACE: the mode protocol, and `valid` for the chosen slot against the facing
  measured at that decision. When the mode allows a delivery but `valid` is false, the only
  valid actions are WAIT and a refresh (a RECHOOSE that does not count against
  `max_rechoices` = 2; at most 2 refreshes per episode). With no valid slot after a refresh
  the episode ends `no_standoff`.

### Continuation (the monitor)

```
monitor_commitment(c, person_measured, base_pose, mpc_state, scene) -> CONTINUE | WITHDRAW | ABORT
```

Polled at 20 Hz from the reach's first tick until the release or the start of the retreat.

- **CONTINUE** when `valid(c, person)`.
- **WITHDRAW** when `valid` has been false on every poll for `invalid_hold` = 0.25 s and the
  withdrawal is recoverable: the measured clearance at the current base pose is at least
  `d_stop + m_park`, and the pre-standoff pose is free against the current facing. The
  decision layer sends the pre-standoff as the MPC's target through the existing
  `/handover_safety/target_request`.
- **ABORT** when `valid` is false and the withdrawal is not recoverable. The decision layer
  requests speed scale 0 (the MPC's existing PAUSED state) and waits; the hard layer keeps the
  last word. When the clearance is at least `d_stop + m_park` again within `abort_wait` = 5 s,
  the monitor withdraws; otherwise the episode ends `aborted` with the existing retreat if the
  hard layer allows it, and `stopped` if it does not. Both are failures on feasible episodes.

A withdrawal is complete when the MPC reports REACHED for the withdrawal target and the base
is within the pre-standoff's arrival tolerance. Only then does the decision state return to
"waiting, refresh forced". A withdrawal that has not completed in 15 s becomes an ABORT.

The three cases asked for:

- **The person turns during TRANSIT or APPROACH.** No reach is committed yet. The STANDOFF
  commitment is re-checked at the pre-standoff decision by the admission rule above (the
  existing re-choice after a turn of more than 35° stays). This is the 6 stale-standoff rows.
- **The hand is withdrawn after OFFER began.** Not a geometric invalidation: the reach
  continues to the offer pose and the existing 10 s take timeout decides, as today.
- **The withdrawal target is itself invalid.** That is "not recoverable": ABORT.

`invalid_hold`, `abort_wait` and the 15 s limit are engineering starting values fixed before
any run; `invalid_hold` is replaced by the response latency G0 measures if that is larger.

### System Overview

```
measured person (20 Hz) ───────────────┬───────────────────────────────┐
                                       v                               v
 decider (rule 1..4 or policy) ── commitment contract ── target / scale request ── handover_safety (hard, unchanged)
       ^ mask (admission)           | monitor: CONTINUE / WITHDRAW / ABORT                 |
       └────────────────────────────┘                                                     v
                                                              scripted base legs, whole-body MPC (unchanged)
```

### Policy, reward, training

- Policy and reward unchanged (Stage 1b's reward; no violation term).
- **Frozen weights first.** The Stage 1 and Stage 1b families are played under the contract.
- **Retraining only if needed.** If no frozen family meets the development criteria, one
  family (`stage4_contract`, seeds 0 to 4, 300000 steps, Stage 1b's recipe) is trained with the
  contract in the environment; a withdrawal is then a timed transition back to the waiting
  state. No checkpoint is picked, no seed is dropped.

### The person's turn (exogenous)

Per episode, drawn once from the episode's own random stream before the episode starts:
whether the person turns, by how much, and `t_turn` = the scripted end of AWAY plus an offset
U(0, 40 s). The same episode gives the same turn to every decider. The old trigger ("1.0 s
after the robot first stood still nearby") is kept as a separate held-out timing law.

### Integration and order of work

1. **G0, the go/no-go check [gz], before any training.** Twelve Gazebo episodes with a
   scripted withdrawal at three points of the reach (early, middle, late) in conditions 32 and
   33 and two static conditions. Measured: whether the target is taken while TRACKING, the
   latency from the request to the base's first motion away, the time to complete, the
   smallest clearance during the withdrawal, and whether the hard layer interrupts it. If the
   target is not taken while TRACKING: pause, new target, resume, measured the same way. If
   neither works, WITHDRAW is removed and the contract is admission plus ABORT.
2. **Calibrate the kinematic withdrawal** (latency and duration) from G0, fitted on eight of
   the twelve episodes and checked on four.
3. **Replay the 13 traced rows** with the contract as development cases.
4. **Development set D [kin]:** 500 new episodes with the exogenous turn (half with a turn),
   plus sets A and B as already-used material. Every choice is made here: the family, frozen
   or retrained, and `m_park` among 0, 0.03 and 0.07 m.
5. **Freeze:** weights, margin, constants, metric code and readings, by checksum.
6. **Confirm [kin]** on sets C and C_turn, opened once.
7. **Transfer [gz]**, with the frozen method.

### Failure Modes and Diagnostics

- **The contract buys zero violations with fewer deliveries.** Detect: deliveries over all
  episodes, `no_standoff` and `aborted` counts, success on the fixed feasible set.
- **Withdraw and refresh loops.** Detect: withdrawals and refreshes per episode; capped at 2.
- **The learned gain disappears under the contract.** Then the gain came from stale, early
  commitments; that is reported as the result.
- **The kinematic withdrawal is wrong.** Detect: the four held-back G0 episodes and the
  transfer batch.
- **The policy exploits the turn's timing law.** Detect: the held-out timing law.

### Novelty and Elegance Argument

The idea of interrupting a long-running action is old. The contribution here is narrower:
a learned governor above an MPC, in a task with a person, where validity is taken out of the
policy and out of the reward and put into a contract that every decider shares, and a
measurement of what the learned part is still worth afterwards. The most interesting outcome
would be that frozen weights keep their advantage with no further learning.

## Claim-Driven Validation Sketch

Feasibility is geometric and decider-independent (the episode's spec and scene). Success on
feasible counts `no_standoff`, `aborted`, `timeout` and `stopped` as failures. The paired
primary measure is over the hand-extends feasible episodes both deciders deliver; the number
of pairs is reported with it, and deliveries over all episodes beside it.

### Claim 1 (dominant): under the contract, the turning-person violations go and the learned gain stays

- **Experiment [kin]:** sets C (1000 episodes of the training distribution with the exogenous
  turn) and C_turn (1000 episodes, every one with a turn), opened once after the freeze.
  Deciders: rule version 2 as it is (the locked reference), rule versions 2 to 4 under the
  contract, the frozen family without and with the contract.
- **Ablations:** admission only (no monitor); monitor only (no admission check of `valid`).
  The 13 traced rows predict 6 for the first and 7 for the second.
- **Metrics:** `stopped` and stop-distance violation episodes against rule version 2; the
  paired `delivery_outside_70_sec` (−2 s); success on feasible (0.10); deliveries over all
  episodes; withdrawals, aborts and refreshes per episode; the held-out reaction delays and the
  held-out timing law.
- **Expected evidence:** violation episodes at or under rule version 2's with the contract and
  above it without; a paired gain beyond −2 s against every rule version under the same
  contract; a stated cost in deliveries or duration.

### Claim 2 (supporting): retraining is not needed

- **Experiment [kin], on set D only:** frozen weights against `stage4_contract` under the same
  contract. Reported as the development result that fixed the method; not confirmed on C.

### Claim 3 (transfer): the same holds where the reach is real

- **Experiment [gz]:** three deciders (rule version 2 as it is, rule version 2 under the
  contract, the frozen policy seed fixed in advance as seed 0). The 34 dining-chair conditions
  once each (102 episodes) and 8 turn conditions (32, 33 and six exogenous turn times) three
  times each (72 episodes): 174 episodes, about 12 hours, after G0's 12.
- **Metrics:** the hard-limit columns, `stopped`, the paired primary difference, withdrawals
  completed, the smallest clearance during a withdrawal, the difference between the simulators
  per condition group.
- **Expected evidence:** zero hard-limit violations; withdrawals above zero in the turn
  conditions and completed; the primary difference of the same sign and size class as [kin].

## Experiment Handoff Inputs

- **Must-prove claims:** 1 and 3. **Gate before everything:** G0.
- **Must-run ablations:** admission only; monitor only; `m_park` at 0, 0.03, 0.07 m (on D).
- **Critical data:** D (development), C and C_turn (confirmation, once), the held-out reaction
  delay sets, the held-out timing law.
- **Highest-risk assumptions:** the MPC takes a withdrawal target while tracking; a margin of
  0.07 m leaves enough valid standoffs at the dining chair; existing weights tolerate the
  `mode_by_hand` protocol they were not trained with.

## Decisions that are the user's

Recommended, not settled: (1) the turning person is handled in the decision layer; (2) the
offer rule becomes `mode_by_hand`; (3) the family is chosen on set D by the pre-stated
criteria; (4) the speed scale stays out of the policy; (5) the sofa follows the three claims.

## Compute & Timeline Estimate

- **Compute:** no GPU training. Kinematic runs: minutes. Retraining, if needed: about 80
  minutes. Gazebo: about 1 hour for G0 and 12 hours for the transfer batch.
- **Timeline:** contract module and tests, 2 days; G0 and calibration, 1 day; development on D
  and the freeze, 1 to 2 days; confirmation, half a day; transfer and analysis, 2 to 3 days.
