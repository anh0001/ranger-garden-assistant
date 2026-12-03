# Round 2 Review

- Route: `manual`, tool `mcp__manual-review__review_reply`, thread `7a5a6743df4b` (same thread).
- Reported reviewer model: `GPT-6.2` (first line of the response). Executor: `claude-fable-5-2`.
- Input: the revised proposal of `round-1-refinement.md`, inlined, with the skill's
  re-evaluation instructions unchanged.

## Parsed

| Dimension | Round 1 | Round 2 |
|---|---|---|
| Problem Fidelity | 8 | 9 |
| Method Specificity | 6 | 7 |
| Contribution Quality | 6 | 7.5 |
| Frontier Leverage | 9 | 9 |
| Feasibility | 6 | 7 |
| Validation Focus | 6 | 7.5 |
| Venue Readiness | 5 | 6 |
| **Overall** | **6.70** | **7.70** |

**Verdict:** REVISE (narrower). **Drift warning:** NONE. The pushback on the MPC trajectory
interface was accepted. Anchor preserved; contribution sharper; complexity appropriate;
frontier leverage appropriate; training signal adequate.

Remaining action items:

1. CRITICAL: `invalid_hold` must not grow with the MPC's response latency (a slow response
   needs an earlier request, not a later one). Remove the hold; withdraw on the first invalid
   measurement; use the measured latency only to judge whether the margin is adequate.
2. CRITICAL: G0 is a real go/no-go gate with pre-stated acceptance conditions. If withdrawal
   fails, admission plus ABORT is a revised method to be evaluated as such, not a silent
   substitute.
3. IMPORTANT: make the recovery a state machine (WITHDRAWING, ABORT_WAIT): publish the
   withdrawal target once; abort if the pre-standoff becomes invalid during the withdrawal;
   re-check the pre-standoff when leaving an abort wait; end retry loops; `slot_free` refers to
   the committed physical slot; completion refers to the withdrawal target, not a stale REACHED.
4. IMPORTANT: keep the hand-mode protocol the same in every geometric ablation, so that the
   effect is attributed to commitment validity; do not conclude "the gain came from stale
   commitments" unless the ablations support it.
5. IMPORTANT: pre-state the calibration tolerances for the kinematic withdrawal, the
   family-level pass rule on D, the margin-selection rule and the tie-break.
6. IMPORTANT: make retraining conditional and consistent (frozen passes: carry forward;
   none passes: train the one family; neither passes: stop before C).
7. IMPORTANT: beside the locked primary measure, report the paired delivery outcomes on the
   fixed feasible set (both, only the policy, only the rule, neither); treat the 6/7 split as a
   diagnostic hypothesis; let the ablations remove a redundant component (decided on D).

Simplifications offered: remove `invalid_hold`; make retraining optional and drop Claim 2 as
a separate claim; let the ablations eliminate a redundant component. Modernization: NONE.

## Raw response

<details>
<summary>Full reviewer response, as returned by the tool</summary>

```
Reviewer-Model: GPT-6.2

# **Round 2 — Research Proposal Re-evaluation**

## **1. Executive assessment**

**The revision is substantially better than Round 1.** The original Problem Anchor is preserved, the dominant contribution is sharper, and the experimental design is more defensible.

The most important improvement is that the proposal now separates three responsibilities that were previously insufficiently distinguished:

- **Learned preference:** where and when the robot should deliver.
- **Commitment validity:** whether a previously selected decision remains appropriate.
- **Hard limits:** what the robot is permitted to execute, independently of the learned policy.

I also accept your pushback against introducing the MPC's predicted trajectory into the governor. For the narrowly defined empirical claim, geometry-based recoverability combined with measured execution latency is a reasonable starting point. Reading the MPC horizon would introduce additional integration complexity that has not yet been demonstrated to be necessary.

However, the revised monitor still contains an important timing error, and the G0 failure branch would permit a materially different method to proceed without explicitly revising the research claim.

**My verdict remains REVISE, but the remaining revisions are considerably narrower. I would not redesign the architecture or add another learning component.**

## **2. Scores**

| Dimension            | Round 1  | Round 2  | Change    |
| -------------------- | -------- | -------- | --------- |
| Problem Fidelity     | 8.0      | **9.0**  | +1.0      |
| Method Specificity   | 6.0      | **7.0**  | +1.0      |
| Contribution Quality | 6.0      | **7.5**  | +1.5      |
| Frontier Leverage    | 9.0      | **9.0**  | —         |
| Feasibility          | 6.0      | **7.0**  | +1.0      |
| Validation Focus     | 6.0      | **7.5**  | +1.5      |
| Venue Readiness      | 5.0      | **6.0**  | +1.0      |
| **Weighted overall** | **6.70** | **7.70** | **+1.00** |

Round 1

# **6.70**

Round 2

# **7.70**

REVISE

Problem Fidelity

9.0/10

Method Specificity

7.0/10

Contribution Quality

7.5/10

Frontier Leverage

9.0/10

Feasibility

7.0/10

Validation Focus

7.5/10

Venue Readiness

6.0/10

Previous score

Improvement

## **3. Problem Fidelity — 9/10**

**Assessment: Problem Anchor preserved.**

The revised delivery-mode protocol resolves the principal drift identified in Round 1. OFFER and PLACE are mutually exclusive, and the policy cannot directly override the person's hand state.

| Original requirement                     | Round 2 assessment |
| ---------------------------------------- | ------------------ |
| Improve human-oriented delivery measures | Preserved          |
| Learning confined to the governor        | Preserved          |
| Whole-body MPC and Nav2 unchanged        | Preserved          |
| Hard limits outside the policy           | Preserved          |
| Person determines delivery mode          | Corrected          |
| No additional perception model           | Preserved          |
| Simulation-only evaluation               | Preserved          |
| Locked performance criteria              | Preserved          |

The policy can still influence the eventual delivery mode indirectly by waiting. That is acceptable because deciding when to commit is explicitly within the governor's responsibility.

The distinction between measured behavioral improvement and actual human comfort is also correctly stated.

I see no reason to change the Problem Anchor.

## **4. Method Specificity — 7/10**

The method is now sufficiently concrete for an engineer to begin implementation. The commitment record, admission predicate, monitor interface, withdrawal completion condition and timeout semantics are meaningful improvements.

However, two issues remain.

### **Issue 1 — Response latency is incorrectly incorporated into&#x20;**`invalid_hold`

**Priority: CRITICAL**

The proposal states:

> `invalid_hold` is replaced by the response latency G0 measures if that is larger.

This is the wrong direction.

A slow MPC response should cause the monitor to initiate withdrawal earlier, not wait longer before initiating it.

Consider an illustrative case in which G0 measures a response latency of 0.60 s.

### **Time between invalidation and physical response**

Illustrative values, not measured results

Original 0.25 s hold

**0.85 s**

0.25 s

0.60 s

Proposed latency replacement

**1.20 s**

0.60 s

0.60 s

Immediate withdrawal request

**0.60 s**

0.60 s

Monitor waiting

MPC response latency

The proposed modification could make the original failure worse.

**Concrete fix:** Remove `invalid_hold` by default. Trigger withdrawal on the first invalid measurement when recovery is permitted.

Keep the two quantities conceptually separate:

\\[ T\_{\mathrm{response}} = T\_{\mathrm{detection}} + T\_{\mathrm{hold}} + T\_{\mathrm{MPC}}. \\]

At 20 Hz, the nominal sampling interval is already 0.05 s. G0 should characterize the additional delay between issuing the withdrawal request and the resulting physical response.

Use that latency and the observed clearance loss during response to assess whether the chosen empirical recovery margin is adequate.

If measurement noise makes immediate invalidation excessively sensitive, introduce a short persistence condition only after development evidence demonstrates that it is necessary. Do not derive its duration from MPC latency.

This change requires no additional network, observation, reward, or MPC interface. It actually simplifies the method.

### **Issue 2 — The monitor is not yet a complete execution state machine**

**Priority: IMPORTANT**

The three-outcome interface is appropriate, but the implementation still needs to distinguish monitoring an active commitment from executing its recovery.

For example:

- Once withdrawal is requested, the original commitment remains invalid. The monitor must not repeatedly publish the withdrawal target on every tick.
- If the pre-standoff becomes invalid during withdrawal, the recovery must transition to ABORT.
- When clearance recovers during ABORT, the pre-standoff must also be revalidated. Clearance recovery alone is insufficient.
- A timeout-triggered ABORT must not create an unlimited withdrawal–abort loop.

The smallest fix is to make the lifecycle explicit.

### **Minimal commitment state machine**

Recovery is a stateful execution procedure, not a repeatedly issued policy action. Normal successful delivery follows the existing release and retreat sequence.

Additionally, define two small interface details:

- `slot_free` must refer to the originally committed physical slot, not a new slot obtained by reinterpreting its bearing relative to the person's changed facing.
- Withdrawal completion must correspond to the specific withdrawal target, rather than a stale REACHED message associated with the previous target.

The code-level observation that the MPC accepts updated targets and makes REACHED be earned again is encouraging. G0 must establish that this works in actual execution.

### **Assessment of your trajectory-interface pushback**

**Accepted.**

I do not require the MPC horizon for this proposal.

Your geometric predicate is an empirical recoverability heuristic, not a proof that the entire withdrawal trajectory is collision-free. That is acceptable because:

- The existing hard limits remain authoritative.
- The claim is comparative and experimental.
- Gazebo directly measures the execution consequences.
- The proposal explicitly disclaims a safety guarantee.

Do not expand the mechanism unless G0 demonstrates that geometry and measured response timing are insufficient.

## **5. Contribution Quality — 7.5/10**

**Assessment: The dominant contribution is now considerably sharper.**

Round 1 presented commitment gating partly as a new mechanism for interrupting long-duration decisions. Round 2 correctly recognizes that interruption itself is established.

The stronger research question is:

> Does the advantage of a learned handover governor survive when the validity of its commitments is enforced independently of its learned preferences?

This is a falsifiable question with meaningful positive and negative outcomes.

| Experimental outcome                         | Scientific interpretation                                                         |
| -------------------------------------------- | --------------------------------------------------------------------------------- |
| Frozen policy passes with the contract       | Learned preferences remain useful without retraining                              |
| Frozen policy fails, retrained policy passes | Adaptation to the changed execution dynamics is necessary for the selected policy |
| Gated rules match the gated policy           | Learning provides insufficient additional benefit under the contract              |
| All gated methods fail the locked criteria   | The proposed contract is inadequate                                               |
| Kinematic results pass but Gazebo fails      | The simplified simulator is insufficient for the claimed transfer                 |

Importantly, the paper no longer needs to claim that runtime monitoring itself is novel.

### **Remaining issue — Attribution between the delivery protocol and commitment validity**

**Priority: IMPORTANT**

The revised contract changes two things:

1. Delivery-mode authority.
2. Admission and continuation validity.

If the original frozen policy is compared with the fully revised gated policy, an improvement cannot necessarily be attributed solely to revocable commitments.

**Concrete fix:** For the mechanism-level comparisons, hold the deterministic hand-mode protocol constant across the policy without geometric validity checking, admission-only, monitor-only, and full-contract conditions.

Keep the original rule version 2 separately as the untouched locked reference.

This does not require a new experimental family. It requires consistent configuration of the existing comparisons.

I would also revise this statement:

> If the learned gain disappears under the contract, then the gain came from stale, early commitments.

That conclusion is too strong. The gain could disappear because of a changed action mask, withdrawal overhead, reduced feasible choices, or incompatibility between the frozen policy and the new execution dynamics.

Report which explanation the ablations actually support.

## **6. Frontier Leverage — 9/10**

**Assessment: Appropriate, not old-school or forced.**

The revised proposal makes even better use of existing learning technology because it no longer assumes that retraining is mandatory.

| Component                        | Decision          | Reviewer assessment        |
| -------------------------------- | ----------------- | -------------------------- |
| MaskablePPO                      | Retain            | Appropriate                |
| Existing policy weights          | Reuse first       | Strong simplification      |
| Deterministic validity predicate | Retain            | Appropriate inductive bias |
| Whole-body MPC                   | Freeze            | Correct                    |
| Violation reward                 | Exclude           | Correct                    |
| Intent predictor                 | Exclude           | Correct                    |
| VLM or LLM planner               | Exclude           | Correct                    |
| MPC trajectory interface         | Exclude initially | Reasonable                 |

### **Is the training signal sufficient?**

Yes, for the current proposal.

The reward already measures delivery success, orientation-related behavior, waiting, duration and human reach. The deterministic commitment contract changes the available actions and execution dynamics without requiring the policy to learn the geometric validity rule.

If retraining becomes necessary, the existing reward can already communicate the cost of unnecessary withdrawals and delays.

I would not add an explicit withdrawal penalty unless development evidence identifies a specific failure that the existing time and delivery costs cannot address.

**There is no missing foundation-model component.**

## **7. Feasibility — 7/10**

The computational feasibility is strong. G0 significantly improves the engineering plan because it tests the highest-risk integration point before investing in retraining.

Nevertheless, one important decision remains unresolved.

### **Issue — G0 failure is treated as permission to change the method**

**Priority: CRITICAL**

The proposal states:

> If neither works, WITHDRAW is removed and the contract is admission plus ABORT.

I disagree with proceeding automatically under that branch.

The proposed contribution concerns revocable commitments that can be withdrawn and refreshed. A system that merely pauses or terminates invalid commitments represents a materially weaker intervention.

It may eliminate violations by sacrificing deliveries rather than by recovering from stale decisions.

### **Recommended G0 decision**

**G0: Can the unchanged MPC execute withdrawal?**

Test retargeting while tracking and the existing pause–retarget–resume alternative.

PASS

Continue with the proposed commitment contract.

FAIL

Stop the proposed method. Reassess the admission-and-abort alternative before confirmation.

**Concrete fix:** Make G0 a genuine go/no-go gate.

Predefine the acceptance conditions for target switching, withdrawal completion, minimum clearance and interference from the hard layer. If neither integration route works, the admission-plus-ABORT alternative must be evaluated as a revised method, under the same original Problem Anchor and locked criteria.

The alternative is not automatically invalid, but it is not automatically equivalent either.

### **Secondary issue — Kinematic calibration needs acceptance criteria**

**Priority: IMPORTANT**

Fitting eight G0 episodes and retaining four is a reasonable lightweight design.

However, specify what constitutes acceptable agreement before performing the calibration:

- Withdrawal completion versus failure.
- Response latency and withdrawal duration.
- Minimum clearance relative to the decision thresholds.
- Preservation of the relevant episode outcome.

The previous fidelity gate primarily established overall episode agreement and duration fidelity. It does not automatically establish withdrawal fidelity.

I do not request a larger simulator. The proposed four held-back episodes can serve as an initial engineering check, followed by the planned Gazebo transfer evaluation. They should not be presented as establishing a general error bound.

## **8. Validation Focus — 7.5/10**

Most of the major validation weaknesses from Round 1 have been addressed.

| Previous concern                         | Round 2 assessment                    |
| ---------------------------------------- | ------------------------------------- |
| Repeated test-set use                    | Resolved in the proposed workflow     |
| Policy-dependent turn timing             | Resolved for the exogenous timing law |
| Policy-dependent feasibility denominator | Resolved                              |
| Missing locked Gazebo reference          | Resolved                              |
| Unnecessary mandatory retraining         | Resolved                              |
| Simulator mismatch                       | Partially resolved through G0         |
| Attribution of the learned advantage     | Mostly resolved                       |

Three refinements remain.

### **Issue 1 — The primary measure is still conditioned on successful delivery**

**Priority: IMPORTANT**

The paired primary measure is evaluated only on episodes where both deciders deliver.

This is better than comparing unrelated successful episodes, but the evaluated subset still depends on policy behavior.

Suppose the contract rejects difficult deliveries. Those episodes disappear from the primary comparison, potentially making the orientation-related improvement look larger.

The fixed feasible set and the locked 0.10 success margin substantially mitigate this concern, but they do not eliminate it.

**Concrete fix:** Preserve the locked primary measure exactly. Alongside it, report the paired delivery outcomes on the fixed feasible set:

| Paired outcome               | Interpretation                        |
| ---------------------------- | ------------------------------------- |
| Both deliver                 | Included in primary paired comparison |
| Only learned policy delivers | Learned policy advantage              |
| Only rule delivers           | Learned policy disadvantage           |
| Neither delivers             | Common failure                        |

Predefine how substantial differences in the paired-success cohort will qualify the primary-metric interpretation.

This requires no new experiments and does not change the user's locked success criteria.

### **Issue 2 — The ablations should not be forced to reproduce a 6/7 partition**

**Priority: IMPORTANT**

The six stale-standoff failures and seven during-reach failures are useful causal development evidence.

However, admission-only and monitor-only interventions need not produce mutually exclusive effects.

For example, the monitor-only condition might invalidate an already stale standoff immediately after reach initiation. It could therefore prevent some of the same six failures that admission checking prevents.

The full admission-plus-monitor method should be evaluated on whether both components earn their place.

### **The intended comparison**

| Condition      | Admission | Monitor |
| -------------- | --------- | ------- |
| Reference      |           |         |
| Admission only |           |         |
| Monitor only   |           |         |
| Full contract  |           |         |

Identical policy weights and hand-mode protocol throughout these four mechanism comparisons.

**Concrete fix:** Treat the 6/7 split as a diagnostic hypothesis, not a required ablation outcome.

If monitor-only prevents the same violations with no meaningful cost in duration or deliveries, acknowledge that the admission component might be redundant.

Conversely, if admission checking prevents unnecessary reaches and withdrawals, its contribution is established even when the violation counts are identical.

This is a stronger test of parsimony.

### **Issue 3 — Make frozen-versus-retrained selection fully operational**

**Priority: IMPORTANT**

Trying frozen weights first is excellent. But Claim 2 currently specifies frozen weights against a retrained family, while the training plan says retraining only happens if frozen weights fail.

These statements are inconsistent.

The cleanest resolution is conditional:

- If a frozen family passes the development criteria, carry it forward without retraining.
- If no frozen family passes, train the single prespecified family and evaluate it on D.
- If neither passes, stop before opening C and C_turn.

Before running D, specify the family-level pass rule across the five seeds, the margin-selection rule and the tie-breaking rule.

The conclusion in the first branch should be **“additional retraining was unnecessary to meet the locked criteria,”** not that retraining could not improve the method.

I support this conditional design. There is no reason to retrain solely to populate a comparison table.

## **9. Venue Readiness — 6/10**

**Priority: IMPORTANT**

This is the only dimension that remains below 7.

The narrower framing improves the robotics paper, but it does not transform the method into a novel general-purpose ML technique.

| Venue     | Round 2 potential, if successful |
| --------- | -------------------------------- |
| NeurIPS   | Low                              |
| ICML      | Low                              |
| ICLR      | Low                              |
| ICRA      | Moderate to good                 |
| IROS      | Good                             |
| IEEE RA-L | Moderate to good                 |

The principal weakness for a top ML venue is that deterministic action validation, interruption and recovery are established ideas. The proposed contribution is their experimentally grounded integration and the resulting separation of learned preference from commitment validity.

**Concrete fix:** Target a robotics venue and make the principal scientific result the matched demonstration of whether learning remains valuable after deterministic invalidation of stale commitments.

Do not add a new learning algorithm merely to improve the ML novelty score.

A robotics-oriented paper built around one convincing empirical result is preferable to an unfocused top-ML submission containing unnecessary algorithmic contributions.

The exact novelty against contemporary robotics literature still requires independent verification before submission. This review assesses the revised mechanism and its stated novelty positioning; I have not inspected the repository, reproduced the experiments, or independently searched for additional closest papers in this round.

## **10. Simplification Opportunities**

Three remaining opportunities:

**1. Remove&#x20;**`invalid_hold`**.** Use immediate invalidation unless measured noise demonstrates a need for persistence. This removes an arbitrary parameter and the problematic latency coupling.

**2. Make retraining genuinely optional.** Delete Claim 2 as a separate experimental claim if frozen weights already pass. Report the absence of additional training as a property of the final method.

**3. Allow the ablations to eliminate redundant components.** If admission-only or monitor-only satisfies the original criteria without a meaningful disadvantage, retain the smaller mechanism. Make this decision on D, never on the confirmation sets.

The proposal is no longer overbuilt. These are refinements rather than structural simplifications.

## **11. Modernization Opportunities**

**NONE.**

The selected combination of masked reinforcement learning, reusable policy weights, deterministic commitment validation and an unchanged model-predictive controller is appropriate for the observed bottleneck.

Adding foundation models would not strengthen the causal explanation or the contribution.

## **12. Drift Warning**

**NONE.**

The original Problem Anchor is preserved.

The revised deterministic mode protocol corrects the localized drift from Round 1. Geometry-based recovery also respects the requirement that learning remain above the unchanged controller.

If G0 fails, an admission-and-abort alternative must still solve the original delivery problem rather than merely reduce violation counts through non-delivery. The locked success and behavioral criteria must remain unchanged.

## **13. Remaining action items**

### **Revision checklist**

0 of 7 completed

Correct response timing

CRITICAL

Remove the coupling between invalid_hold and MPC latency. Prefer immediate invalidation.

Define the G0 pass/fail decision

CRITICAL

Do not silently substitute admission-plus-ABORT when withdrawal fails.

Complete recovery lifecycle

IMPORTANT

Specify WITHDRAWING and ABORT_WAIT states, target acknowledgment, revalidation and retry termination.

Lock mechanism attribution

IMPORTANT

Use the same hand-mode protocol in every geometric-gating ablation.

Define calibration and development criteria

IMPORTANT

Freeze withdrawal-fidelity tolerances, seed aggregation, margin selection and tie-breaking.

Resolve conditional retraining

IMPORTANT

Retrain only when frozen families fail on D; avoid unnecessary training comparisons.

Qualify evaluation interpretation

IMPORTANT

Report paired delivery outcomes and avoid assuming an exclusive 6/7 ablation partition.

None of these revisions requires a new network, reward function, observation representation, MPC implementation or substantially larger benchmark.

## **14. Final verdict**

# **REVISE**

# **7.70/10**

Problem Anchor

Preserved

Dominant contribution

Sharper

Method complexity

Appropriate

Frontier leverage

Appropriate

Training signal

Adequate

Implementation contract

Needs revision

Confirmatory experiment

Not yet ready

The central research mechanism is now credible. I would approve beginning implementation of the contract and preparing G0, but I would not yet approve the final confirmatory experiments.

The primary remaining obstacle is not novelty, insufficient model capacity, or a weak training signal. It is the operational correctness of the withdrawal mechanism.

**Do not redesign the research.** Correct the latency handling, make the recovery lifecycle exhaustive, and establish a genuine G0 acceptance gate.

The most compelling outcome remains the simplest one: existing learned weights retain their human-oriented behavioral advantage after their long-duration commitments become revocable, without additional training and without changing the underlying controller.
```

</details>
