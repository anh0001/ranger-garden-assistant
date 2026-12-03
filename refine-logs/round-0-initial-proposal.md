# Research Proposal: Validity-gated commitments for a learned handover governor above a whole-body MPC

Date: 2026-12-02. Source idea: `docs/forge/rl-reference-governor-di-atas-mpc/forged-idea.md`.
Evidence so far: Stages 0 to 3 (`docs/sim_handover_baseline.md`, `docs/sim_handover_policy.md`).
Every number below is tagged **[kin]** (the kinematic episode simulator) or **[gz]** (Gazebo
Fortress). Nothing here is a real-robot result, and nothing here is a safety claim.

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

## What exists, and where it differs from the forged idea

Built and measured (Stages 0 to 3):

- A scripted seated person in Gazebo, published as ground truth and as "measured" through a
  fault injector; a hard layer outside the decisions (`handover_safety`: stop distance 0.15 m,
  gripper height cap, watchdog, release permit, final speed scale); rule versions 1 to 4.
- A kinematic episode simulator that models time, not dynamics (the MPC is a duration and a
  park pose). It passed a fidelity gate against 204 Gazebo rows before any training: outcome
  agreement 0.961 and 1.000, primary-measure error at most 1.40 s, duration within 10 % [kin
  against gz].
- A MaskablePPO governor: `Discrete(39)` actions (35 standoff slots = 7 bearings × 5 distances,
  WAIT, OFFER, PLACE, RECHOOSE), a 399-dimensional observation (14 global terms, 35 slots × 11
  features), decisions at the standoff choice and every 0.5 s at the pre-standoff.
- Results [kin]: against rule version 2, the policy families improve the paired primary
  measure by 8.5 to 17.1 s with success inside the locked margin. In Gazebo, one seed per
  family on 34 conditions (one repetition) keeps the ordering on the primary measure (−18.7 s
  and −21.1 s) and has zero hard-limit violations in 114 episodes [gz].
- The failure that remains [kin]: with the offer lock trained in (Stage 3), set B has 1, 3, 3,
  3, 3 violation episodes per seed against rule version 2's 1. All 13 rows were replayed. In
  every one the person turns after the standoff was chosen: in 7 rows 0.25 to 1.5 s after the
  reach began; in 6 rows during the transit, after which the policy offers from the standoff
  chosen against the old facing. The violating ticks come 7 to 11 s after the reach begins.
- Two uncomfortable results that stay in the record [kin]: only the Stage 1 family as trained
  (the old reward, no lock) holds all three pre-stated readings, and training with the lock
  showed no gain over playing the Stage 1b weights with the lock.

Deviations from the forged idea, to be confirmed or reverted by the user:

| Forged idea | As built | Proposed here |
|---|---|---|
| The policy sets the speed scale in transit and final approach | The speed scale stays with rule version 2 | Keep it out of the policy for this paper; report it as a non-contribution |
| The policy does not choose between handover and set-down | The policy has OFFER and PLACE actions | Keep the actions but gate them on the person's hand (below), which returns the choice to the person |
| T2: the policy runs in Gazebo, dining chair then sofa | One repetition, one seed per family, dining chair only | A pre-stated Gazebo batch on the dining chair; the sofa after its access test, outside the core claims |

## Technical Gap

Prior work places the learned part in the same layer but never has a person who changes after
the decision. Learned base placement (BHyRL, N2M2, Naik et al.) chooses a base pose for a
static object pose. RL over a whole-body MPC (RM-Planner) proposes sub-goals in a static
scene. Human-aware handover planners (Sisbot et al.) score safety, visibility and arm comfort
with fixed cost terms and no learning. A hard filter plus a learned reward was tested with
people only for assisted dressing with a fixed arm. A self-play handover preprint reports that
policies exploit a scripted partner's timing.

Where the current pipeline breaks: the governor's actions are commitments with a long tail.
A standoff choice is executed for about 20 s and a reach for 5 to 11 s, and both are computed
against the person's facing at one instant. The existing mask checks validity only at the
standoff choice. The existing reactions are a re-choice when the facing has turned more than
35° and a re-choice when the standoff has been non-free for 0.5 s; neither fired in the 6
stale-standoff rows, and neither exists during the reach.

Why naive fixes are not enough:

- **Reward shaping.** Training with the offer lock, a mask, did not teach the policy to avoid
  these episodes, and a violation penalty would be a soft term for something the user defined
  as a hard reading. The reward's −2 for `stopped` is already there.
- **A larger stop distance.** It moves the knife edge; it does not remove the stale decision.
- **Letting the base retreat while under the stop distance.** It loosens a locked hard limit
  and was never exercised in Gazebo (0 of 12 episodes).
- **More observation.** The policy already observes "facing turned"; the 13 rows show it does
  not act on it reliably.

The smallest adequate intervention: make validity a property of the commitment, checked when
it is made and until it can no longer be undone, in the decision layer, in code shared by
every decider. The offer lock of Stage 2b is one such check (the hand is out). Two more are
missing: the standoff is still valid for the person as measured now, and the reach is still
valid while it runs.

A frontier-native alternative was considered and not taken: a learned person-intent predictor
(or a VLM reading the person's posture) feeding the policy. The repository has no person
perception, the scripted person has one turn per episode, and the 13 rows need no prediction:
the turn has already happened, 7 to 11 s before the violation. The learned part stays where it
earns its place, in choosing among valid commitments.

## Method Thesis

- **One-sentence thesis:** a learned governor above an MPC should act through commitments
  whose preconditions are re-checked against the measured person at commit time and until the
  point of no return; with these commit gates as action masks and target withdrawals, the
  policy keeps its gain on the human measure and the turning-person violations go away without
  touching the hard layer or the reward.
- **Why this is the smallest adequate intervention:** three predicates over quantities the
  code already computes (hand extended, slot free, predicted park clearance); no new network,
  no new observation, no new reward term, no change below the decision layer.
- **Why this route is timely:** learning is being placed above classical controllers across
  mobile manipulation; what such a layer must guarantee about its own stale decisions, when
  the scene contains a person, has not been written down or measured.

## Contribution Focus

- **Dominant contribution:** commit gates for a learned handover governor: the definition, the
  integration with action masking and with the MPC target interface, and a pre-registered
  evaluation showing which gate removes which failure and what each costs in the human measure
  and in feasibility.
- **Supporting contribution:** the evaluation protocol itself as a reusable artefact: a
  kinematic episode simulator with a fidelity gate against Gazebo, a primary measure that
  cannot be gamed by where the robot stands, and readings fixed by checksum before each run.
- **Explicit non-contributions:** a new RL algorithm; a new MPC; a safety guarantee; a model of
  human comfort; perception; the speed scale as a learned action; real-robot results.

## Proposed Method

### Complexity Budget

- **Frozen or reused:** the whole-body MPC, Nav2, the base handover gate, `handover_safety`
  with every hard limit, the route search, rule versions 1 to 4, the kinematic simulator, the
  observation (version 2, 399 values), the reward of Stage 1b, MaskablePPO and its
  hyperparameters.
- **New trainable components:** none beyond the existing policy network. One family is
  retrained inside the gates.
- **New non-trainable code:** one module of three predicates and one withdrawal procedure,
  used by the kinematic simulator and by `handover_baseline.py` alike.
- **Tempting additions not used:** an intent predictor; a recurrent policy; a violation term in
  the reward; a learned speed scale; a learned margin; curriculum over turn timing.

### System Overview

```
measured person (20 Hz) ──────────────┬───────────────────────────────┐
                                      v                               v
  decider (rule 1..4 or policy) ── commit gates ── target / scale request ── handover_safety (hard, unchanged)
        ^  action mask                 |  withdraw                              |
        └──────────────────────────────┘                                       v
                                                   Nav2 / scripted base legs, whole-body MPC (unchanged)
```

Episode phases as today: AWAY, TRANSIT (to the pre-standoff), APPROACH, OFFER or PLACE (the
MPC's reach), WAIT, RELEASE, RETREAT.

### Core Mechanism: three gates

All three read the **measured** person, the same data the decider and the hard layer read.
`d_stop` = 0.15 m is the hard stop distance. `m_park` is a margin for the difference between
the predicted and the real park pose.

1. **G-hand (exists as the `hand_and_place` offer lock).** OFFER is valid only when the hand is
   measured extended, or the wait has reached 12.0 s. PLACE is valid only when a table standoff
   exists and the hand is extended or the wait has reached 3.0 s. This returns the choice
   between handover and set-down to the person's hand, as the forged idea asked.
2. **G-fresh (new), at the OFFER or PLACE answer.** Recompute, against the facing measured
   now, (a) that the chosen slot is free and (b) the predicted clearance at the park pose,
   `c_park`. The commitment is valid when the slot is free and `c_park ≥ d_stop + m_park`.
   When it is not, OFFER and PLACE are masked and the only valid actions are WAIT and a
   **refresh**: a RECHOOSE that does not count against `max_rechoices` (2), capped at 2
   refreshes per episode. If no slot is valid after a refresh the episode ends `no_standoff`,
   which is a non-delivery and not a violation, as rule version 2 ends today.
3. **G-turn (new), during the reach.** On every 20 Hz tick of the reach, while the measured
   clearance is still at least `d_stop + m_park`, recompute `c_park` against the current
   facing. When it falls under `d_stop + m_park`, the decision layer withdraws: it re-targets
   the MPC to the pre-standoff pose through the existing `/handover_safety/target_request`,
   and returns to the pre-standoff decision state with a refresh forced. The hard layer is not
   bypassed and not changed; a withdrawal is an ordinary target.

Starting values, fixed before any run: `m_park` = 0.07 m (the largest park difference between
the two simulators seen in Stage 2; the park model's mean error is 0.019 m). No other
constant is new.

Input and output of the module:

- `commit_valid(kind, slot, person_measured, wait_sec, scene) -> bool` for kind in
  {OFFER, PLACE}, used to build the mask at every pre-standoff decision.
- `reach_valid(slot, person_measured, base_pose, scene) -> bool`, polled during the reach.
- `withdraw()`: target the pre-standoff, set the decision state to "waiting, refresh forced".

### Policy and training signal

- Policy: unchanged architecture and observation. The gates enter as the action mask (the
  policy answers with its best valid action) and as environment dynamics (a withdrawal is a
  transition back to the waiting state, with its time cost).
- Reward: Stage 1b's, unchanged (+1 delivered, −1 not delivered, −2 `stopped`, −0.02 per s
  outside ±70° over the delivery, −0.02 per s of waiting, −0.002 per s of duration, −0.33 per m
  of the person's reach; γ 0.999). No violation term: the gates, not the reward, carry it.
- Why this is the main novelty: the claim is about where validity lives. It is not a claim
  that the policy learns safety.

### Modern Primitive Usage

- **Primitive:** masked on-policy RL (MaskablePPO) as a discrete decision governor above a
  model-predictive controller.
- **Exact role:** it chooses among the commitments the gates allow (which standoff, when to
  stop waiting, when to re-choose) to minimise the time the robot spends out of the person's
  view and the person's reach, at equal success.
- **Why not a larger model:** the decision is 39-way over a 399-value geometric observation
  with a scripted person; nothing in the bottleneck is perceptual or linguistic. This proposal
  is intentionally conservative about foundation models.

### Integration

- Kinematic simulator: `handover_env.py` builds the mask with `commit_valid`;
  `handover_episode.py`'s reach loop polls `reach_valid` and performs the withdrawal as a timed
  transition (the reach's elapsed share of travel back to the pre-standoff, plus the fitted
  switch time of 0.40 s).
- Gazebo: `handover_baseline.py` uses the same module in its wait loop and during the reach.
  One integration point must be checked before any batch: whether `whole_body_mpc` accepts a
  new target while TRACKING. If it does not, the withdrawal is: scale request to 0 (the MPC's
  existing PAUSED state), then the new target, then the scale back.
- Rule versions 1 to 4 pass through the same gates (they live in shared code), so every
  comparison is gated against gated, with rule version 2 as on disk kept as the locked
  reference.

### Training Plan

One family, `stage4_gated`, seeds 0 to 4, 300000 steps each, Stage 1b's recipe with the three
gates in the training environment. One change to the training distribution, stated in
advance: the time of the person's turn is drawn uniformly between the standoff choice and the
end of the reach (today it is tied to the moment the robot first stands still nearby), so
that the gates are exercised in training. No checkpoint is picked, no seed is dropped.

Beside it, with no training: the Stage 1 and Stage 1b weights played with the gates. If the
trained family does not beat the played ones by the locked threshold, the played weights are
carried forward and the paper says so.

### Failure Modes and Diagnostics

- **The margin removes too many standoffs.** Detect: the share of feasible episodes and the
  `no_standoff` count against the ungated rows. Mitigation: the ablation `m_park` = 0.03 m,
  reported, not tuned on the test sets.
- **Withdraw and refresh loops.** Detect: refreshes and withdrawals per episode, duration.
  Mitigation: the cap of 2; after it, WAIT until the timeout.
- **The gain disappears under the gates.** Detect: reading (b) of the success condition. Then
  the honest result is that the learned gain came from early, stale commitments; it is
  reported as the finding.
- **The kinematic simulator hides the effect.** Its MPC is a duration and a park pose. Detect:
  the Gazebo batch, which is the only place a reach is real.
- **The policy exploits the scripted turn timing.** Detect: a held-out turn-timing set, as the
  held-out reaction delays are used today.

### Novelty and Elegance Argument

Closest work and the exact difference:

- **Learned base placement (BHyRL, N2M2):** one decision against a static target. Here the
  target is a person who moves after the decision, and the contribution is what happens to the
  decision afterwards.
- **RL sub-goals over a whole-body MPC (RM-Planner):** the classical layer filters motion. Here
  the filter is on the decision's own preconditions, above the motion layer, and the hard
  limits stay a separate layer below.
- **Shielding and action masking in safe RL:** masks are computed from the state at the
  decision. A commit gate extends the mask over the commitment's duration and adds a defined
  way back (withdraw, refresh) when the precondition fails later.
- **Human-aware handover planners:** fixed costs, no learning and no measured account of
  stale decisions.

This is a modest, mechanism-level contribution with a measured before and after, not a new
learning method. The paper is one idea: the three gates are one predicate family, and one of
them already exists in the code and in the results.

## Claim-Driven Validation Sketch

All readings are written and checksummed before any run. Sets A and B are not used for any
claim.

### Claim 1 (dominant): commit gates remove the turning-person violations and keep the gain

- **Minimal experiment [kin]:** two new test sets drawn once: set C (1000 episodes of the
  training distribution, a new seed) and set C_turn (1000 episodes, every one with a turn,
  its time uniform between the standoff choice and the end of the reach). Deciders: rule
  versions 2 to 4 as on disk and gated; `stage1b` weights ungated and gated; `stage4_gated`.
- **Ablations:** G-fresh off; G-turn off; `m_park` = 0 and 0.03 m. These show which gate
  removes which kind of row (the 13 traced rows predict 6 for G-fresh, 7 for G-turn).
- **Metrics:** `stopped` episodes and stop-distance violation episodes against rule version 2;
  the paired `delivery_outside_70_sec` (threshold −2 s); success on feasible (margin 0.10);
  the share of feasible episodes; refreshes and withdrawals per episode; the held-out reaction
  delay sets and a held-out turn-timing set.
- **Expected evidence:** violation episodes at or under rule version 2's on both sets with all
  gates on, above it with either new gate off; a paired gain that stays beyond −2 s; a
  measurable cost in feasibility or duration, reported.

### Claim 2 (supporting): the learned choice still matters once every decider is gated

- **Minimal experiment [kin]:** gated policy against gated rule versions 2 to 4 on sets C and
  C_turn; trained with the gates against played with the gates.
- **Metric:** the paired primary difference and the locked secondary metrics that got worse.
- **Expected evidence:** a gain of at least 2 s against every gated rule version. If the played
  weights match the trained ones, the simpler one is the method.

### Claim 3 (transfer): the ordering and the absence of violations hold where the reach is real

- **Minimal experiment [gz]:** the 34 dining-chair conditions plus 6 turn-timing variants of
  conditions 32 and 33, three repetitions, two deciders (gated rule version 2 and one gated
  policy seed fixed in advance as seed 0): 240 episodes, about 16 hours.
- **Metrics:** the hard-limit columns, `stopped`, the paired primary difference, the number of
  withdrawals actually executed by the MPC, and the difference between the two simulators per
  condition group.
- **Expected evidence:** zero hard-limit violations; the gates exercised (withdrawals above
  zero in the turn variants); the same sign and size class of the primary difference as in the
  kinematic simulator.

## Experiment Handoff Inputs

- **Must-prove claims:** 1 and 3.
- **Must-run ablations:** each new gate off; `m_park` at 0, 0.03 and 0.07 m; trained against
  played.
- **Critical data and metrics:** sets C and C_turn (new, drawn once), the held-out reaction
  delay sets, a held-out turn-timing set; `delivery_outside_70_sec`, success on feasible,
  `stopped`, violation episodes, feasibility share.
- **Highest-risk assumptions:** the MPC accepts a withdrawal while tracking; the park margin
  of 0.07 m leaves enough feasible standoffs at the dining chair, where the table already
  covers the front of the person; the kinematic reach model is good enough to rank deciders
  after the gates remove the knife-edge cases.

## Decisions that are the user's

Recommended here, not settled: (1) the turning person is handled in the decision layer, with
the hard limits as locked; (2) the family carried forward is decided by Claim 2's result, not
before; (3) the offer rule is `hand_and_place`; (4) the speed scale stays out of the policy
for this paper; (5) the sofa follows after the three claims.

## Compute & Timeline Estimate

- **GPU-hours:** none for training (CPU, about 80 minutes for five seeds). Gazebo: about 16
  hours of wall time on the workstation for Claim 3.
- **Data or annotation cost:** none; the person is scripted.
- **Timeline:** gates and tests in shared code, 2 days; pre-stated readings, training and the
  kinematic evaluation, 1 day; the MPC withdrawal check and the Gazebo batch, 2 to 3 days;
  analysis and write-up, 2 days.
