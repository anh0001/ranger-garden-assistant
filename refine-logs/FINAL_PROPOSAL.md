# Research Proposal: Revocable commitments for a learned handover governor above a whole-body MPC

Every number is tagged **[kin]** (kinematic episode simulator) or **[gz]** (Gazebo Fortress).
No real-robot result, no safety claim, no claim about measured human comfort: the claims are
about pre-stated behavioural measures. The work is an empirical investigation of a learned
decision layer under revocable commitments, not a new RL algorithm.

## Problem Anchor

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

## Technical Gap

The governor's decisions run for a long time: a standoff choice for about 20 s, a reach for 5
to 11 s. Each is computed against the person's facing at one instant. In the kinematic
simulator, all 13 stop-distance violation rows of the newest policy family are a person who
turned after the standoff was chosen: 7 during the reach, 6 during the transit, after which
the policy offered from the stale standoff [kin]. The violating ticks come 7 to 11 s after the
reach begins. Reward changes did not remove these rows, and the policy already observes that
the facing turned.

Interrupting a long-running action is established (interruptible options, conditions on
durative actions, run-time shields, reactive mobile handover; the reviewer's citations, to be
verified). The open, measurable question is: when stale commitments are invalidated by a
deterministic layer the policy does not control, does the learned governor's advantage on the
human-oriented measures survive, and does it need retraining?

## Method Thesis

- **Thesis:** a learned handover governor can keep its advantage over fixed decision rules
  when the person changes after the decision, if its long-running decisions are revocable
  commitments: deterministic admission, continuation, withdrawal and abort conditions, enforced
  apart from the learned policy and above an unchanged whole-body controller and unchanged hard
  limits.
- **Separation of responsibilities:** the policy holds the preference (where and when); the
  contract holds validity; `handover_safety` holds the hard limits.

## Contribution Focus

- **Dominant contribution:** the commitment contract for a learned governor above an MPC, and
  the matched comparisons that attribute its effect.
- **Supporting contribution:** none.
- **Non-contributions:** a new RL algorithm, a new MPC, a safety guarantee, a comfort model,
  perception, a learned speed scale, real-robot results.

## Proposed Method

### Complexity Budget

- **Frozen or reused:** the MPC, Nav2, the base gate, `handover_safety`, the route search,
  rule versions 1 to 4, the kinematic simulator, the 399-value observation, Stage 1b's reward,
  MaskablePPO and its hyperparameters, the existing policy weights, the baseline's retreat
  motions.
- **New trainable components:** none unless every frozen family fails on set D.
- **New code:** one module (`handover_commitment.py`) shared by both simulators' deciders.
- **Not used:** an intent predictor, a recurrent policy, a violation term or a withdrawal
  penalty in the reward, a learned margin, the MPC's predicted trajectory.

### The commitment and its predicate

A commitment is a record: `kind` (STANDOFF, OFFER or PLACE), `standoff_pose` and `park_pose`
in world coordinates as fixed at admission, `facing_at_admission`, `t_admit`. `d_stop` =
0.15 m. `m_park` is a pre-stated parameter, chosen on set D among 0, 0.03 and 0.07 m under
the eligibility rule below; it is not an error bound.

```
valid(c, person) := pose_free(c.standoff_pose, person) and clearance(c.park_pose, person) >= d_stop + m_park
```

`pose_free` is evaluated on the committed physical pose against the person as measured now.
The slot's index is not re-read against the new facing.

### When each commitment is checked

| Commitment | Checked | By |
|---|---|---|
| STANDOFF (the transit, about 20 s) | at its admission, and again at the next decision (the admission of OFFER or PLACE) | the action mask |
| OFFER or PLACE (the reach, 5 to 11 s) | at its admission, then on every poll at 20 Hz until the release | the continuation state machine |

The transit is not monitored continuously. A standoff that went stale during the transit is
caught before the reach starts; this is the case of the 6 stale-standoff rows.

### Delivery mode protocol (decided by the hand)

| Measured state | Mode | Valid actions |
|---|---|---|
| hand extended | handover | OFFER (if admitted), WAIT, RECHOOSE |
| hand not extended, waited under 3.0 s | none yet | WAIT, RECHOOSE |
| hand not extended, waited 3.0 s or more, table standoff exists | set-down | PLACE (if admitted), WAIT, RECHOOSE |
| hand not extended, no table standoff, waited under 12.0 s | none yet | WAIT, RECHOOSE |
| hand not extended, no table standoff, waited 12.0 s or more | handover | OFFER (if admitted) |

OFFER and PLACE are never valid together. The policy decides where and when.

### Admission (the action mask)

- STANDOFF: today's mask plus `valid`.
- OFFER and PLACE: the mode protocol, and `valid` for the committed standoff against the
  facing measured at that decision. When the mode allows a delivery but `valid` is false, the
  valid actions are WAIT and a refresh (a RECHOOSE outside `max_rechoices`; at most 2 per
  episode). With no valid standoff after a refresh the episode ends `no_standoff`.

### The withdrawal (one procedure, built from the baseline's retreat)

A withdrawal is the retreat the baseline already performs after a delivery, started early and
with the object still held. It has three legs and one active-leg state
(`HAND_BACK | CARRY | BASE_BACK`). Each leg runs through the code path it uses today.

| Leg | What runs (existing) | Complete when (measured after the leg began) | Interrupted by |
|---|---|---|---|
| HAND_BACK | the slide: the decider's loop sends the MPC a target that moves back along the approach by the retreat distance (0.15 m, at most to the carry pose), on the hard layer's target request | the measured tool pose is within the MPC's reach tolerance of the slide's end | ending the loop (no further targets) and requesting scale 0, which pauses the MPC |
| CARRY | the arm is handed to the trajectory controller, the base to navigation, and the planned arm motion to the carry pose runs | the existing completion of that motion | not interrupted by the contract (see below) |
| BASE_BACK | the scripted base leg to the pre-standoff along the route search, through the base gate | the base is within the pre-standoff's arrival tolerance | the leg's per-cycle hook ends the leg; the base is stopped when the leg ends, as today |

CARRY moves the arm toward the robot's own body, away from the person, and lasts a few
seconds. Whether it can be cancelled midway was not verified in the code, so the contract does
not rely on it: validity and the destination are evaluated again when CARRY ends, the hard
layer acts during it as it does today, and G0 records its duration and the clearance during
it. If G0 shows a hard-layer stop or a clearance loss beyond the acceptance during CARRY, G0
fails. Two implementation checks follow from this (round 5 review): CARRY must end in bounded
time or with a failure outcome, and a hard-layer stop raised during CARRY must be kept and
acted on when polling resumes.

```
request_withdrawal(commitment):
    leg = leg_from_measurement()      # arm at the carry pose -> BASE_BACK;
                                      # arm on the trajectory controller, not at carry -> CARRY;
                                      # otherwise HAND_BACK, from the tool pose measured now
    if leg == HAND_BACK and mpc_integration == "pause_retarget_resume":
        request_scale(0)              # the governor's own request
    start(leg)
    if governor_scale_request == 0:
        request_scale(normal)         # only the governor's request is restored
    t_w = now; attempts += 1

cancel_withdrawal():
    HAND_BACK: end the slide loop; request_scale(0)
    CARRY:     nothing; the cancellation takes effect when CARRY ends
    BASE_BACK: end the leg through its per-cycle hook (the base is stopped); request_scale(0)
```

`mpc_integration` is the route that passed G0 (retargeting while tracking, or pause, retarget
and resume). `request_scale` changes only what the governor asks for; the hard layer still
decides what reaches the MPC and the base gate, and nothing here raises a scale the hard layer
lowered. G0 checks this explicitly. The MPC's reported state is not used for completion, so a
controller that never leaves TRACKING cannot block it. The withdrawal is complete when
BASE_BACK is. A route search that finds no route for BASE_BACK counts as "the pre-standoff is
no longer free".

### Continuation (a state machine)

Polled at 20 Hz during the reach, HAND_BACK and the waits; at the scripted leg's own cycle
(about 10 Hz) during BASE_BACK; once, at its end, for CARRY.

`recoverable(person, base) :=` the measured clearance at the current base pose is at least
`d_stop + m_park`, and the pre-standoff pose is free against the person as measured now.

On each poll the conditions are evaluated in this order, and the first that applies decides:
(1) a stop reported by the hard layer; (2) a timeout of the current state; (3) the retry
budget; (4) validity and recovery.

| State | Condition (in the order above) | Next |
|---|---|---|
| any | the hard layer reports a stop | the hard layer's outcome stands (`stopped`) |
| ACTIVE (the reach runs) | `valid` | ACTIVE; at the release, end RELEASED |
| ACTIVE | not `valid`, `recoverable` | `request_withdrawal`; WITHDRAWING |
| ACTIVE | not `valid`, not `recoverable` | request scale 0 once; ABORT_WAIT |
| WITHDRAWING | 15 s since `t_w`, and `attempts` = 2 | `cancel_withdrawal`; end ABORTED |
| WITHDRAWING | 15 s since `t_w`, and `attempts` = 1 | `cancel_withdrawal`; ABORT_WAIT |
| WITHDRAWING | the pre-standoff is no longer free | `cancel_withdrawal`; ABORT_WAIT |
| WITHDRAWING | the active leg is complete, and it is not the last | start the next leg |
| WITHDRAWING | BASE_BACK is complete | end RETURNED: the decision state is "waiting, refresh forced" |
| ABORT_WAIT | 5 s in this state | end ABORTED |
| ABORT_WAIT | `attempts` = 2 | stay until the 5 s timeout |
| ABORT_WAIT | `recoverable` | `request_withdrawal` (from the leg the measurement calls for; restores the scale request); WITHDRAWING |

During CARRY the first three WITHDRAWING rows are evaluated when the motion ends.

End ABORTED: the outcome is `aborted`; the existing retreat runs if the hard layer permits,
otherwise the outcome is `stopped`. The withdrawal is requested on the first poll where
`valid` is false; there is no hold. Bounds: at most two withdrawal attempts per commitment and
two refreshed commitments per episode, so no loop is unbounded. A hand withdrawn after OFFER
began is not an invalidation; the existing 10 s take timeout decides. The hard layer keeps the
last word in every state.

### Policy, reward, training (conditional)

Policy and reward unchanged. The two existing families (Stage 1 and Stage 1b weights, five
seeds each) are played under the contract on set D.

- A frozen family passes: it is carried forward. The statement in the paper is "additional
  retraining was unnecessary to meet the locked criteria".
- No frozen family passes: one family (`stage4_contract`, seeds 0 to 4, 300000 steps, Stage
  1b's recipe) is trained with the contract in the environment and evaluated on D.
- Neither passes: the work stops before sets C and C_turn are opened, and that is the result.

### The person's turn (exogenous)

Drawn once per episode before it starts: whether the person turns, by how much, and `t_turn`
= the scripted end of AWAY plus U(0, 40 s). The same episode gives every decider the same
turn. The old trigger (1.0 s after the robot first stood still nearby) is a held-out timing
law.

### Order of work and its gates

1. **G0 [gz], go or no-go.** Twelve Gazebo episodes with a scripted withdrawal (the procedure
   above) early, in the middle and late in the reach, in conditions 32 and 33 and two static
   conditions (all three legs each). Two of the twelve start from a governor pause (scale request 0), to test the
   restoration. Retargeting while tracking is tried first; pause, retarget and resume second.
   Acceptance, pre-stated, for one of the two routes in all twelve:
   - the hand's first motion away from the person comes within 1.0 s of the request;
   - the withdrawal completes (all three legs) within 15 s;
   - the smallest measured clearance during the withdrawal is at least `d_stop` + 0.02 m and
     at most 0.05 m under the clearance at the request;
   - the hard layer never reports a stop during the withdrawal, every hard-limit column is 0,
     and the scale that reaches the MPC is never above what the hard layer allows.

   Interruption checks, in four further episodes (one per row; sixteen episodes in all,
   about one hour): `cancel_withdrawal` during HAND_BACK (the tool stops within 0.5 s and
   stays); `cancel_withdrawal` during BASE_BACK (the base stops within 0.5 s); a cancellation
   requested during CARRY (it takes effect when CARRY ends; the duration of CARRY and the
   smallest clearance during it are recorded and fall under the acceptance above); a recovery
   from ABORT_WAIT with the arm already at the carry pose (it resumes at BASE_BACK and does
   not repeat the first two legs). All four must hold for G0 to pass.

   G0 records, per episode `i`, the clearance at the request `c_request,i` and the smallest
   clearance until completion `c_min,i`, and from them
   `dc_G0_max = max_i max(0, c_request,i − c_min,i)`.

   **Pass:** continue, and `mpc_integration` is the passing route. **Fail:** the method as
   proposed is not implementable above the unchanged MPC and stops here. A contract of
   admission plus ABORT is a different and weaker method; it would need a revised proposal and
   the user's decision, under the same anchor and locked criteria.
2. **Calibration of the kinematic withdrawal**, fitted on eight G0 episodes, checked on four.
   Pre-stated tolerances on the four: completion agrees in 4 of 4; latency within 0.25 s;
   duration within the larger of 20 % and 1.0 s; smallest clearance within 0.03 m. A failed
   check stops the kinematic claims until the withdrawal model is corrected. Four episodes are
   an engineering check, not an error bound.
3. **The 13 traced rows** replayed under the contract as development cases.
4. **Development on set D [kin]** (500 new episodes with the exogenous turn, half with a
   turn; sets A and B as already-used material). Pre-stated rules:
   - *Family pass rule:* for the mean over the five seeds and for at least four of the five:
     `stopped` and violation episodes at most rule version 2's as it is; the paired primary
     measure at most −2.0 s against rule version 2 as it is and under the contract; success on
     feasible at most 0.10 below rule version 2's.
   - *Margin eligibility:* for a mechanism that contains the monitor, only margins with
     `m_park >= dc_G0_max + m_reserve`, `m_reserve` = 0.02 m. (A loss of 5 mm leaves 0.03 and
     0.07 m; 20 mm or 50 mm leaves 0.07 m; above 50 mm G0 has failed.) Admission alone has no
     withdrawal, so all three margins are eligible for it. Ineligible margins are still run on
     D and reported as ablations.
   - *Margin rule:* the smallest eligible `m_park` with which the family passes.
   - *Tie-break between passing families:* the higher success on feasible, then the more
     negative paired primary measure.
   - *Smaller mechanism:* if admission alone or the monitor alone passes and is not worse
     than the full contract by a locked threshold (2 s on the primary, 0.10 on success, 0.05
     on deliveries over all episodes), the smaller one is the method.
5. **Freeze** by checksum of one record, with the constants, the metric code and the readings:

   ```
   selected_method = {
       "policy_family":   stage1 | stage1b | stage4_contract,
       "weights":         the five seeds' files (frozen or retrained),
       "mechanism":       P-A | P-M | P-AM,
       "margin":          m_park,
       "mpc_integration": the route that passed G0,
       "gazebo_seed":     0,
   }
   ```
6. **Confirmation [kin]** on sets C and C_turn, opened once, for `selected_method`.
7. **Transfer [gz]** for `selected_method`.

### Failure Modes and Diagnostics

- **Zero violations bought with fewer deliveries.** Detect: deliveries over all episodes,
  `no_standoff` and `aborted` counts, the paired delivery outcomes below.
- **The learned gain disappears under the contract.** The four mechanism conditions and the
  outcome mix separate the explanations: the hand-mode mask alone (condition P0), fewer valid
  standoffs (admission), withdrawal overhead (monitor), or weights off their training
  distribution (the retrained family, if the branch is reached). The paper reports the one the
  data supports and says so when it cannot tell.
- **Noise fires withdrawals.** Detect: withdrawals in episodes without a turn on D.
- **The kinematic withdrawal is wrong.** Detect: step 2 and the transfer batch.
- **The policy exploits the timing law.** Detect: the held-out timing law.

### Novelty and Elegance Argument

Interruption of long-running actions is old. The contribution is narrower: in a learned
governor above an MPC, in a task with a person, validity is taken out of the policy and the
reward and put into a contract every decider shares, and what the learned part is still worth
is measured. The most interesting outcome would be that frozen weights keep their advantage
without further learning.

## Claim-Driven Validation Sketch

Feasibility is geometric and the same for every decider. Success on feasible counts
`no_standoff`, `aborted`, `timeout` and `stopped` as failures. The locked primary measure is
unchanged: paired over the hand-extends feasible episodes both deciders deliver.

Beside it, the paired delivery outcomes (both deliver; only the policy; only the rule;
neither), on two fixed denominators: all feasible episodes, and the hand-extends feasible
episodes the primary measure draws from. Pre-stated qualification, applied on each: when "only
the rule" exceeds "only the policy" by more than 0.05 of the episodes, the primary difference
is reported as a difference on a cohort the policy narrowed, not as a gain on its own.

### Claim 1 (dominant): under the contract, the turning-person violations go and the learned gain stays

- **Experiment [kin]:** sets C (1000 episodes of the training distribution with the exogenous
  turn) and C_turn (1000 episodes, each with a turn), opened once after the freeze.
- **Confirmatory method:** `selected_method`, all five seeds.
- **Deciders:** rule version 2 as it is (the locked reference); rule versions 2 to 4 under
  `selected_method`'s mechanism and margin; the selected weights in the four mechanism
  conditions with the identical hand-mode protocol and the selected margin: P0 (the protocol
  only), P-A (admission), P-M (the monitor), P-AM (both). One of P-A, P-M and P-AM is the
  confirmatory method; the other three are ablations.
- **Pass rule on C and on C_turn:** the family pass rule of step 4, unchanged: the mean over
  the five seeds and at least four of the five, with the locked thresholds.
- **Metrics:** `stopped` and violation episodes against rule version 2; the paired primary
  measure; success on feasible; deliveries over all episodes; the paired delivery outcomes;
  withdrawals, aborts and refreshes per episode; the held-out reaction delays and the held-out
  timing law.
- **Expected evidence:** `selected_method` at or under rule version 2's violation episodes
  and P0 above them; a paired gain beyond −2 s against every rule version under the same
  mechanism; a stated cost in deliveries or duration. What the result means follows the
  selection:

  | Selected on D | Reading if confirmed |
  |---|---|
  | P-A | admission was sufficient; no withdrawals are expected or claimed |
  | P-M | the monitor was sufficient |
  | P-AM | both components were needed under the smaller-mechanism rule |
  | frozen weights | additional retraining was unnecessary to meet the locked criteria |
  | `stage4_contract` | retraining was needed under the tested policy families and development procedure |

  The 6 stale-standoff rows and the 7 reach rows are a diagnostic hypothesis for P-A and P-M:
  they need not split that way, since the monitor can catch a stale standoff on the reach's
  first poll.

### Claim 2 (transfer): the same holds where the reach is real

- **Experiment [gz]:** three deciders: rule version 2 as it is; rule version 2 under
  `selected_method`'s mechanism and margin; `selected_method` with the weights of seed 0
  (fixed in advance). The 34 dining-chair conditions once (102 episodes) and 8 turn conditions
  (32, 33 and six exogenous turn times) three times (72 episodes): 174 episodes, about 12
  hours.
- **Metrics:** the hard-limit columns; `stopped` and violation episodes; success on the fixed
  feasible set; delivery counts and the paired delivery outcomes; the paired primary
  difference; for a mechanism with the monitor, withdrawals requested and completed and the
  smallest clearance during a withdrawal; the difference between the simulators per condition
  group, with [kin] computed for the same conditions and the same seed.
- **Transfer criteria, pre-stated.** Two statements, judged separately on the same batch.
  - *Common conditions:* every hard-limit column is 0; the method's `stopped` and violation
    episodes are at most rule version 2's as it is; success on feasible is at most 0.10 below
    rule version 2's.
  - *"The improvement transfers"* (the anchored comparison): the common conditions, and the
    paired primary difference against rule version 2 **as it is** is negative and at least
    half of the [kin] difference on the same conditions. "In full" when it reaches −2.0 s.
  - *"The learned advantage transfers"* (the contribution): the common conditions, and the
    paired primary difference against rule version 2 **under the same mechanism and margin**
    is negative. "In full" when it reaches −2.0 s. When the first statement holds and this
    one does not, the reading is: in Gazebo the learned part did not add to the contract. "The
    contract helped" is said only when rule version 2 under the contract also beats rule
    version 2 as it is in the same batch.
  - *Whether the monitor was exercised* (for P-M or P-AM; not applicable to P-A), reported as
    one of: withdrawals were requested and at least one ended RETURNED followed by a delivery
    or a pre-stated end ("autonomous recovery shown in Gazebo"; the return to the pre-standoff and a delivery
    after it are counted separately); withdrawals were requested
    and all ended ABORTED ("invalidation shown, recovery not shown"); no withdrawal was
    requested ("the monitor was not exercised; G0 remains the only evidence for the
    withdrawal"). A requested withdrawal that ends in a hard-layer stop fails the common
    conditions.

## Experiment Handoff Inputs

- **Gate before everything:** G0. **Must-prove claims:** 1 and 2.
- **Must-run comparisons:** P0, P-A, P-M, P-AM; `m_park` at 0, 0.03, 0.07 m (on D only).
- **Critical data:** D (development), C and C_turn (confirmation, once), the held-out reaction
  delay sets, the held-out timing law.
- **Highest-risk assumptions:** the unchanged MPC executes the hand-back leg when retargeted
  during a reach, and the carry-pose motion is short and harmless while it cannot be
  cancelled (both G0); some eligible margin leaves enough valid standoffs at the dining chair;
  existing weights tolerate the hand-mode protocol they were not trained with.

## Decisions that are the user's

Recommended, not settled: (1) the turning person is handled in the decision layer; (2) the
offer rule becomes the hand-mode protocol; (3) the family is chosen on set D by the rules
above; (4) the speed scale stays out of the policy; (5) the sofa follows the two claims;
(6) what to do if G0 fails.

## Compute & Timeline Estimate

- **Compute:** no GPU training. Kinematic runs: minutes. Retraining, only if the branch is
  reached: about 80 minutes. Gazebo: about 1 hour for G0 (sixteen episodes), about 12 hours for the transfer.
- **Timeline:** contract module and tests, 2 days; G0 and calibration, 1 day; development on D
  and the freeze, 1 to 2 days; confirmation, half a day; transfer and analysis, 2 to 3 days.

---

Status: final version of the `research-refine` run of 2026-12-02 (five review rounds, verdict
READY at 8.65 from a reviewer that reports itself as GPT-6.2, manual route). It is a design:
nothing in it has been run. The citations named by the reviewer are not yet verified.

## Amendments after the final version

**2026-12-03, `recoverable` (the user's decision).** Asked whether "not recoverable" should
stay an abort as written above or whether the base may back off, the user answered "boleh
mundur" (it may back off). Reading applied: a withdrawal may start from inside the margin
band, so

    recoverable(person, base) := the measured clearance at the current base pose is at least
    d_stop (no m_park), and the pre-standoff pose is free against the person as measured now.

`valid` is unchanged (it keeps `m_park`), the order of the withdrawal's legs is unchanged
(HAND_BACK, CARRY, BASE_BACK), and the table's row "not `valid`, not `recoverable`" remains
for a pre-standoff that is not free or has no route. A base below `d_stop` is the hard
layer's stop, as before. Not changed by this amendment and to be settled when G0's criteria
are pre-stated: G0's acceptance asks a smallest clearance of `d_stop` + 0.02 m during a
withdrawal, which a withdrawal that starts inside the band (seen at 0.157 to 0.161 m in
synthetic kinematic episodes) cannot meet by construction; G0's scripted withdrawals do not
start there, so G0 as written does not test that case.

**2026-12-03, seeds (approved by the user).** D `random.Random(20261206)`, persons
8000000 + j, 500 episodes, every second one turning; C 20261204, persons 6000000 + j, 1000;
C_turn 20261205, persons 7000000 + j, 1000 (`handover_turn_sets.py`).

**2026-12-03, a withdrawal that starts inside the margin band is a kinematic claim only (the
user's choice, "Opsi A").** It is not tested in Gazebo: G0 keeps its acceptance as written
(`d_stop` + 0.02 m) for its scripted withdrawals, none of which starts inside the band, and
no transfer claim (C2) covers that case. The limit is to be stated wherever the withdrawal's
results are reported: this near-person behaviour has only run in the kinematic simulator.

**2026-12-05, Claim 1 narrowed after the kinematic withdrawal's calibration failed twice (the
user's decision, "ok saya pilih C+D").** R011 and R011b did not pass (plan items 34 and 36).
The R011b note, written and checksummed before its check, says that the kinematic claims about
the withdrawal then stay stopped until the model is corrected and that Stage 4's withdrawal
results are Gazebo's. That consequence is applied as written. What changes is the scope of
Claim 1; no criterion, threshold or set is relaxed.

- Claim 1 [kin] is claimed only for the mechanisms without the monitor, P0 and P-A. Checked in
  the code on 2026-12-05: the monitor is on for P-M and P-AM only (`ContractSettings.monitor`),
  and without it the kinematic episode never enters the withdrawal model
  (`ContractEpisode._deliver` returns the plain delivery; the withdrawal timing is reached only
  through the monitor). The limit that goes with it: the park pose model's error against
  Gazebo (the model nearer the person by up to 0.069 m, farther by up to 0.010 m at the park
  pose); between a middle request and the park pose the kinematic clearance is not measured
  against Gazebo (0.044 m in the model's favour was seen at a middle request).
- P-M and P-AM still run on set D, to select only, with the withdrawal's timing bracketed: the
  nominal model and the errors measured in Gazebo (the early advance up to 0.154 m in the first
  second, of which the slide's part is bounded by the driver's 0.15 m cap; the early BASE_BACK
  up to 1.42 s, a sample maximum; and the other side, the model 1.2 s longer). Their kinematic
  numbers are not claims.
- Every claim about the monitor and the withdrawal comes from Gazebo (M7). M7 is not read as a
  confirmation of Claim 1 [kin].
- The cost, stated now: in Stage 3's traced rows 7 of 13 are a person who turns after the
  reach began. Admission cannot see such a turn, so Claim 1 as narrowed may not answer the
  anchored bottleneck; that answer can only come from Gazebo.

Touched and not settled by this amendment (to be stated with the user in R014 before D, R021
before C and C_turn, R026 before M7): Block 2's attribution of the effect to the monitor (no
kinematic claim, and M7 has no P-A against P-M isolation); Block 3's smallest-mechanism rule
where it compares P-A with P-M; anti-claim A1 under a monitor mechanism; Claim 2's "the same
holds" and Block 4's "at least half of the [kin] difference", which refer to a kinematic number
that is no longer a claim for a monitor mechanism; the P-M and P-AM columns of the runs on C
and C_turn (description only); the amendment of 2026-12-03 ("Opsi A": a withdrawal that starts
inside the margin band is a kinematic claim only and is not tested in Gazebo), under which that
case is now claimed nowhere; and what a candidate that passes under the nominal model but not
under the bracket means for selection on D (the author's reading: not selectable; the user has
not decided it).
