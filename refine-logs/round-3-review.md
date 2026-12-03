# Round 3 Review

- Route: `manual`, tool `mcp__manual-review__review_reply`, thread `7a5a6743df4b` (same thread).
- Reported reviewer model: `GPT-6.2` (first line of the response). Executor: `claude-fable-5-2`.
- Input: the changed sections of `round-2-refinement.md`, inlined in full, with a list of the
  sections left unchanged since round 2.

## Parsed

| Dimension | Round 1 | Round 2 | Round 3 |
|---|---|---|---|
| Problem Fidelity | 8 | 9 | 9.5 |
| Method Specificity | 6 | 7 | 8 |
| Contribution Quality | 6 | 7.5 | 8 |
| Frontier Leverage | 9 | 9 | 9 |
| Feasibility | 6 | 7 | 8 |
| Validation Focus | 6 | 7.5 | 8 |
| Venue Readiness | 5 | 6 | 6.5 |
| **Overall** | **6.70** | **7.70** | **8.30** |

**Verdict:** REVISE, by the strict verdict rule; "eligible for READY" once three items are
resolved. **Drift warning:** NONE. Simplification: NONE. Modernization: NONE. The central
method is accepted; no further architectural change is recommended.

Remaining action items:

1. CRITICAL (method): leaving ABORT_WAIT publishes a target but never restores the speed
   scale request, so the MPC can stay paused. Define one withdrawal command procedure that
   follows the route G0 verifies; a timeout with the retry budget spent ends the commitment;
   completion must not need a state change that never happens when the MPC stays TRACKING.
2. IMPORTANT (method and validation): the clearance loss G0 measures must limit which
   margins may be selected: `m_park` at least the largest observed loss plus a reserve
   (0.02 m), for mechanisms with the monitor.
3. IMPORTANT (validation): confirmation and transfer must follow whatever configuration
   development freezes (weights frozen or retrained; admission, monitor or both), and the gated
   rule baselines get the same mechanism and margin.

Minor: apply the same seed aggregation and locked thresholds on the confirmation sets; state
the transfer criterion in numbers; report success on feasible and delivery counts in Gazebo;
report the paired delivery outcomes on the full feasible set and on the hand-extends subset.

## Raw response

<details>
<summary>Full reviewer response, as returned by the tool</summary>

```
Reviewer-Model: GPT-6.2

# **Round 3 — Research Proposal Re-evaluation**

## **1. Executive assessment**

**The proposal has improved substantially again. The research architecture is now mature, focused, and close to READY.**

All seven Round 2 action items have been addressed in substance. In particular, the removal of `invalid_hold`, the explicit recovery state machine, the genuine G0 go/no-go gate, and the conditional reuse of existing policy weights are strong revisions.

I no longer see a reason to redesign the research mechanism, change the learning architecture, introduce another reward term, or expand the experimental scope.

However, I identify three remaining operational inconsistencies:

- The state machine does not explicitly restore the MPC speed scale when recovering from `ABORT_WAIT`.
- The empirical clearance-loss measurements from G0 are not connected to the selection of `m_park`.
- The confirmatory experiments still assume a frozen policy with the full contract, although the development procedure can select retrained weights or a smaller mechanism.

These are narrow implementation and validation issues, not objections to the research direction.

## **2. Scores**

| Dimension            | Round 1  | Round 2  | Round 3  | Change    |
| -------------------- | -------- | -------- | -------- | --------- |
| Problem Fidelity     | 8.0      | 9.0      | **9.5**  | +0.5      |
| Method Specificity   | 6.0      | 7.0      | **8.0**  | +1.0      |
| Contribution Quality | 6.0      | 7.5      | **8.0**  | +0.5      |
| Frontier Leverage    | 9.0      | 9.0      | **9.0**  | —         |
| Feasibility          | 6.0      | 7.0      | **8.0**  | +1.0      |
| Validation Focus     | 6.0      | 7.5      | **8.0**  | +0.5      |
| Venue Readiness      | 5.0      | 6.0      | **6.5**  | +0.5      |
| **Weighted overall** | **6.70** | **7.70** | **8.30** | **+0.60** |

### **Proposal improvement across review rounds**

Round 1

### **6.70**

Round 2

### **7.70**

Round 3

### **8.30**

Overall improvement

# **+1.60 points**

REVISE

The remaining REVISE verdict follows your strict verdict rule. It is not an indication that the central scientific idea is inadequate.

## **3. Problem Fidelity — 9.5/10**

**Assessment: The original Problem Anchor is preserved.**

| Original requirement                         | Round 3 assessment |
| -------------------------------------------- | ------------------ |
| Improve human-oriented delivery measures     | Preserved          |
| Resolve failures caused by stale commitments | Directly addressed |
| Learning confined to the governor            | Preserved          |
| Whole-body MPC and Nav2 unchanged            | Preserved          |
| Hard limits enforced independently           | Preserved          |
| Person determines delivery mode              | Preserved          |
| Locked success and violation criteria        | Preserved          |
| Simulation-only research                     | Preserved          |
| No additional perception or prediction       | Preserved          |

The most important improvement is that the mechanism addresses the observed cause of failure rather than merely suppressing its consequences through reward shaping or more conservative stopping.

The physical-pose representation is particularly appropriate. Fixing `standoff_pose` and `park_pose` in world coordinates prevents the validity check from accidentally evaluating a different commitment when the person's facing changes.

I also accept the decision not to monitor continuously during transit. Revalidating the standoff before initiating the reach directly addresses the six observed stale-standoff failures. Continuous transit monitoring would introduce additional complexity without demonstrated necessity.

The paper should simply be precise about which commitments are revalidated at phase boundaries and which are monitored continuously.

**No change to the Problem Anchor is required.**

## **4. Method Specificity — 8/10**

The mechanism is now sufficiently specified for implementation.

The commitment representation, validity predicate, immediate invalidation, bounded recovery attempts, physical target identity, and withdrawal completion conditions form a coherent execution contract.

One operational omission remains.

### **Issue 1 — Recovery from PAUSED does not explicitly resume motion**

**Priority: CRITICAL**

Consider the following state transitions:

| State transition         | Command                   |
| ------------------------ | ------------------------- |
| ACTIVE → ABORT_WAIT      | Request speed scale 0     |
| ABORT_WAIT → WITHDRAWING | Publish withdrawal target |
| WITHDRAWING → RETURNED   | Wait for completion       |

After entering `ABORT_WAIT`, the requested speed scale is zero. Publishing a new withdrawal target does not necessarily restore the MPC's ability to move.

Unless the existing MPC automatically clears PAUSED when receiving a new target, the robot can remain paused until the withdrawal times out.

The same concern applies if G0 selects pause–retarget–resume rather than direct retargeting as the supported integration route.

**Concrete fix:** Define one shared withdrawal command procedure that follows whichever integration route passes G0.

### **Required withdrawal command semantics**

Restoring the governor's normal speed request must not override restrictions imposed by the hard layer.

A conceptual interface is sufficient:

```
request_withdrawal(target, integration_mode):    if integration_mode == "pause_retarget_resume":        request_pause()    publish_target_once(target)    if governor_pause_is_active():        restore_normal_scale_request()
```

The actual implementation must follow the command ordering verified in G0.

Two small implementation details should also be made explicit:

- A withdrawal timeout must take precedence over starting another recovery when the retry budget has been exhausted.
- When the MPC remains continuously in TRACKING during retargeting, the completion check must recognize a fresh execution status associated with the new target rather than requiring a state transition that might never occur.

These are execution semantics, not new research components.

Apart from this omission, I accept the state machine. I would not request additional states, a trajectory-prediction interface, or a more elaborate recovery planner.

## **5. Contribution Quality — 8/10**

**Assessment: The dominant contribution is now sharp and appropriately scoped.**

The proposal has successfully moved away from claiming that interruption or runtime monitoring is itself novel.

Instead, it asks a specific empirical research question:

> Does the behavioral advantage of a learned handover governor survive when its long-duration commitments are independently revocable?

The mechanism is compact.

### **Final contribution structure**

**Learned preference**

Where and when should the robot deliver?

Existing MaskablePPO governor

**Revocable commitment contract**

Is the decision still valid, and should it be withdrawn?

Dominant research contribution

**Hard limits and motion execution**

What motion is permitted and executable?

Existing hard layer, MPC and Nav2

The four mechanism conditions are now particularly valuable:

| Condition | Hand protocol | Admission | Monitor |
| --------- | ------------- | --------- | ------- |
| P0        | Identical     | —         | —       |
| P-A       | Identical     | Yes       | —       |
| P-M       | Identical     | —         | Yes     |
| P-AM      | Identical     | Yes       | Yes     |

This isolates the effect of admission and continuation checking without introducing unnecessary neural-network variants.

The rule permitting a smaller mechanism to replace the full contract is also scientifically desirable. It prevents the authors from retaining a component merely because it was originally proposed.

### **Is this genuinely novel?**

The contribution is potentially publishable as a robotics mechanism and empirical finding. It is not a fundamentally new reinforcement-learning primitive.

The strongest novelty would come from demonstrating that:

- The learned decision advantage survives independent validity enforcement.
- The observed stale-commitment failures are substantially reduced.
- The improvement is not explained by rejecting difficult delivery episodes.
- Existing weights can achieve this without additional training.

The combination is more compelling than claiming novelty for the individual predicates.

I would not ask for another mechanism to strengthen novelty. Exact literature-level originality still needs verification before submission.

## **6. Frontier Leverage — 9/10**

**Assessment: Appropriate. Neither old-school nor forced.**

The problem does not warrant a foundation model.

The relevant information is already present in the measured person state, and the failure arises because an existing decision becomes obsolete during execution.

| Technique                        | Reviewer decision        |
| -------------------------------- | ------------------------ |
| MaskablePPO                      | Retain                   |
| Existing learned weights         | Reuse first              |
| Deterministic admission checking | Retain if justified by D |
| Runtime commitment monitoring    | Retain if justified by D |
| Whole-body MPC                   | Unchanged                |
| Additional reward shaping        | Unnecessary              |
| Recurrent policy                 | Unnecessary              |
| Human-intent prediction          | Unnecessary              |
| VLM or LLM                       | Unnecessary              |
| Diffusion policy                 | Unnecessary              |

### **Training signal**

The existing training signal remains adequate for the proposed objective.

The reward already accounts for delivery success, waiting time, duration, human reach and orientation-related behavior. Withdrawals introduce time and delivery consequences through the environment itself.

There is therefore no demonstrated need for a withdrawal penalty.

The conditional training strategy is preferable to making retraining mandatory:

**Evaluate existing frozen weights on D**

Pass

Reuse weights. No additional training.

Fail

Retrain one prespecified family.

Pass: freeze the method.

Fail: stop before confirmation.

This is a disciplined use of learning. The proposal adds learning capacity only if existing capacity demonstrably fails.

## **7. Feasibility — 8/10**

G0 is now a genuine and meaningful go/no-go gate. Its acceptance conditions are substantially more concrete than in Round 2.

I accept the following decisions:

- Test withdrawal before training.
- Stop if neither MPC integration route succeeds.
- Calibrate the kinematic withdrawal model using Gazebo.
- Check calibration on held-back episodes.
- Avoid claiming that four calibration episodes establish a general error bound.

One important inconsistency remains.

### **Issue 2 — G0 clearance loss is disconnected from margin selection**

**Priority: IMPORTANT**

G0 permits the clearance during withdrawal to fall by up to 0.05 m relative to the clearance at the withdrawal request.

However, development can subsequently select any of these margins:

\\[ m\_{\mathrm{park}}\in\\{0,\ 0.03,\ 0.07\\}\ \mathrm{m}. \\]

The recovery condition is:

\\[ c\_{\mathrm{request}}\geq 0.15+m\_{\mathrm{park}}. \\]

Consider a withdrawal beginning exactly at its permitted threshold, followed by the maximum clearance loss allowed by G0.

### **Effect of clearance loss during withdrawal**

Illustrative boundary calculation, not an experimental prediction

Clearance loss after withdrawal request

**50 mm**

0 mm

25 mm

50 mm

Below 150 mm stop distance

At or above stop distance

| Margin | Request clearance | Remaining clearance |
| ------ | ----------------- | ------------------- |
| 0 mm   | 150 mm            | 100 mm              |
| 30 mm  | 180 mm            | 130 mm              |
| 70 mm  | 220 mm            | 170 mm              |

This illustrates why passing G0 at comfortable starting clearances does not automatically justify using a zero-margin recovery threshold.

The proposal correctly states that the margin is not a certified error bound. Nevertheless, G0's measured clearance loss should influence which margins are eligible for selection.

**Concrete fix:** For mechanisms containing the withdrawal monitor, introduce an empirical eligibility condition before choosing the smallest passing margin on D:

\\[ m\_{\mathrm{park}} \geq \Delta c\_{\mathrm{G0}}^{\max} + m\_{\mathrm{reserve}}, \\]

where

\\[ \Delta c\_{\mathrm{G0}}^{\max} = \max_i \left[ c\_{\mathrm{request},i} - c\_{\min,i} \right]\_+. \\]

The existing 0.02 m G0 clearance reserve is a reasonable candidate for \\(m\_{\mathrm{reserve}}\\).

For example:

| Maximum observed clearance loss | With 20 mm reserve | Eligible candidate margins |
| ------------------------------- | ------------------ | -------------------------- |
| 5 mm                            | 25 mm              | 30, 70 mm                  |
| 20 mm                           | 40 mm              | 70 mm                      |
| 50 mm                           | 70 mm              | 70 mm                      |

This is an empirical engineering rule, not a formal safety guarantee. If detection and measurement delays contribute additional clearance loss, they should be accounted for in the development assessment.

The smaller margins can still be reported as development ablations.

This correction requires no additional network, controller interface or separate experimental campaign. It connects measurements already collected in G0 to a decision already made on D.

## **8. Validation Focus — 8/10**

The proposed validation is now substantially stronger.

| Previous concern                   | Round 3 status                      |
| ---------------------------------- | ----------------------------------- |
| Test-set contamination             | Resolved                            |
| Policy-dependent main turn timing  | Resolved                            |
| Policy-dependent feasibility       | Resolved                            |
| Missing locked rule baseline       | Resolved                            |
| Confounded hand-mode ablations     | Resolved                            |
| Mandatory retraining               | Resolved                            |
| Assumed 6/7 failure partition      | Resolved                            |
| Successful-delivery selection bias | Addressed through paired outcomes   |
| Arbitrary policy selection         | Addressed through development rules |

One remaining inconsistency concerns the different outcomes that development can select.

### **Issue 3 — Confirmation does not follow every development branch**

**Priority: IMPORTANT**

Development can select one of the following mechanisms:

- Admission only.
- Monitor only.
- Full admission-plus-monitor contract.

It can also select either existing frozen weights or retrained weights.

However, the confirmation section still specifies:

> the frozen family in four mechanism conditions

and predicts that P-AM is the successful method.

Similarly, the Gazebo evaluation specifies:

> the frozen policy, seed 0 fixed in advance

and expects completed withdrawals.

These statements are not valid for every permitted development outcome.

For example, if admission-only passes and is selected as the smaller adequate mechanism, completed withdrawals should not be expected from that method.

If retrained weights are selected, the Gazebo transfer must evaluate those weights rather than the original frozen family.

**Concrete fix:** Freeze the selected method as an explicit configuration.

```
selected_method = {    "policy_family": selected_family,    "weights": selected_weights,    "mechanism": selected_mechanism,    "margin": selected_margin,    "mpc_integration": g0_passing_route,    "gazebo_seed": 0,}
```

All confirmatory claims should refer to this frozen configuration.

| Development result         | Confirmatory interpretation                        |
| -------------------------- | -------------------------------------------------- |
| P-A selected               | Admission checking is sufficient                   |
| P-M selected               | Runtime monitoring is sufficient                   |
| P-AM selected              | Both components earn their place                   |
| Frozen weights selected    | Additional training was unnecessary                |
| Retrained weights selected | Adaptation was required under the tested procedure |
| No configuration passes    | Stop before confirmation                           |

The four mechanism ablations remain useful with identical weights and the same hand protocol. However, the primary confirmatory method must be whichever configuration was frozen on D.

The gated rule baselines must receive the same selected mechanism and margin.

This is a correction to the experimental contract, not a request for additional experiments.

### **Two minor validation clarifications**

**Confirmatory acceptance rules.** Explicitly state that the same seed-aggregation rule and locked thresholds used to define a passing method are applied to the untouched confirmation sets. Define the transfer criterion quantitatively where possible rather than relying solely on the phrase “same sign and size class.”

The Gazebo batch should also report success on the fixed feasible set and delivery counts, using the already available episode outcomes.

**Primary-metric cohort qualification.** The paired-outcome qualification is a good addition. Ideally, report it both over the full feasible set and over the fixed hand-extends feasible subset eligible for the primary measure. This prevents a small but important subset from being obscured by the larger denominator.

Neither clarification requires new data collection or a change to the locked primary measure.

## **9. Venue Readiness — 6.5/10**

**Priority: IMPORTANT — venue positioning, not method expansion.**

This remains the only dimension below 7.

The proposal is becoming a credible focused robotics paper, but its contribution is still not a sufficiently general learning-method advance for NeurIPS, ICML or ICLR.

| Venue     | Potential if executed successfully |
| --------- | ---------------------------------- |
| NeurIPS   | Low                                |
| ICML      | Low                                |
| ICLR      | Low                                |
| ICRA      | Moderate to good                   |
| IROS      | Good                               |
| IEEE RA-L | Moderate to good                   |

The weakness is not poor engineering. It is that action interruption, deterministic validity conditions and runtime recovery are established concepts.

The distinctive contribution is their integration with learned preference above a whole-body MPC, together with a carefully attributed empirical result.

**Concrete fix:** Retain the robotics venue positioning already stated in the Problem Anchor. Present the result as an empirical investigation of learned decision quality under revocable commitments rather than a general-purpose new RL algorithm.

I would not add another learning module, task domain, robot platform or user study merely to raise this score.

For the intended robotics venues, the proposal's readiness is higher than its score under the requested top-tier ML standard.

## **10. Simplification Opportunities**

**NONE.**

The revised proposal is already sufficiently compact.

It has one commitment record, one validity predicate, one margin, one recovery state machine and no mandatory new training.

The development rule that allows admission-only or monitor-only to replace the full contract is itself the appropriate simplification mechanism.

Further deletion before obtaining development evidence would risk removing a component that addresses a demonstrated failure mode.

## **11. Modernization Opportunities**

**NONE.**

The combination of masked RL, deterministic runtime validity, conditional weight reuse and unchanged MPC is appropriate.

Introducing a foundation model would not improve the observed bottleneck and could compromise the clarity of the contribution.

## **12. Drift Warning**

**NONE.**

The original Problem Anchor remains intact.

The proposal still aims to improve the prespecified human-oriented delivery behavior of the mobile manipulator while maintaining the original violation, stopping and success criteria.

The method has not drifted into perception, intent prediction, learned whole-body control or simply avoiding difficult delivery attempts.

## **13. Remaining action items**

### **Remaining revision checklist**

0/3 completed

Complete pause–retarget–resume semantics

CRITICAL · Method

Define restoration of the normal speed request, using the route verified in G0.

Connect G0 measurements to margin eligibility

IMPORTANT · Method / validation

Use the observed clearance loss and empirical reserve to constrain margin selection.

Make confirmation follow the selected configuration

IMPORTANT · Validation

Handle frozen or retrained weights and admission-only, monitor-only or full-contract outcomes consistently.

These are the three substantive remaining revisions. The minor metric clarifications can be incorporated into the existing evaluation contract.

No additional research modules or substantial experiments are required.

## **14. Final verdict**

Round 3 verdict

# **REVISE**

# **8.30/10**

Problem Anchor

Preserved

Dominant contribution

Focused

Method complexity

Minimal

Frontier leverage

Appropriate

Training signal

Adequate

Research architecture

Accepted

Novel learning algorithm needed

No

Implementation semantics

Minor revision

Validation contract

Minor revision

**I accept the central method. I do not recommend further architectural refinement.**

The remaining issues are sufficiently narrow that they can be corrected without changing the thesis, contribution, training architecture or computational budget in any meaningful way.

Once the three remaining action items are resolved, I would consider the proposal eligible for READY, with G0 retained as its empirical feasibility gate.

Importantly, the proposal does not need successful experimental results to receive a READY design verdict. It needs a coherent, implementable method and a validation procedure capable of establishing whether that method succeeds or fails.

This review is based on the supplied proposal revisions, not independent code inspection, experimental reproduction or a new literature search. The MPC's actual withdrawal behavior and the exact literature-level novelty therefore remain empirical and bibliographic uncertainties, respectively.

**The next priority is implementation and G0, not another expansion of the research idea.**
```

</details>
