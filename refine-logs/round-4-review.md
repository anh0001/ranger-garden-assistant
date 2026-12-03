# Round 4 Review

- Route: `manual`, tool `mcp__manual-review__review_reply`, thread `7a5a6743df4b` (same thread).
- Reported reviewer model: `GPT-6.2` (first line of the response). Executor: `claude-fable-5-2`.
- Input: the changed sections of `round-3-refinement.md`, inlined, with a list of what was unchanged.

## Parsed

| Dimension | Round 3 | Round 4 |
|---|---|---|
| Problem Fidelity | 9.5 | 9.5 |
| Method Specificity | 8 | 8.5 |
| Contribution Quality | 8 | 8 |
| Frontier Leverage | 9 | 9 |
| Feasibility | 8 | 8 |
| Validation Focus | 8 | 8.5 |
| Venue Readiness | 6.5 | 6.5 |
| **Overall** | **8.30** | **8.45** |

**Verdict:** REVISE ("the research idea itself is READY; the complete experimental proposal is
narrowly REVISE"). **Drift warning:** NONE. Simplification: NONE. Modernization: NONE. All
round 3 items are resolved.

Remaining action items:

1. CRITICAL (method): the withdrawal now has three legs with different executors; a speed
   scale of 0 is only known to pause the MPC. State, per leg, how it completes and how it is
   interrupted, resume from the leg the measured configuration calls for, and have G0 verify it.
2. IMPORTANT (validation): the Gazebo transfer criterion must also compare the selected method
   with rule version 2 under the same contract, or a gain that comes from the contract alone
   would count as transfer of the learned advantage.

Minor: say whether the monitor was exercised in the transfer batch (withdrawals completed,
all aborted, or never requested); if `stage4_contract` is selected, say retraining was needed
"under the tested policy families and development procedure".

## Raw response

<details>
<summary>Full reviewer response, verbatim from the tool result</summary>

````
Reviewer-Model: GPT-6.2

# **Round 4 — Research Proposal Re-evaluation**

## **1. Executive assessment**

**The three Round 3 action items have been resolved in substance.** The minor validation clarifications have also been incorporated correctly.

The executor's independent correction regarding the MPC target is particularly valuable. Reusing the existing hand-back, carry-pose and base-return sequence is more concrete and technically credible than assuming that the whole-body MPC directly accepts a pre-standoff base pose as its target.

The proposal now has a focused contribution, a disciplined conditional training strategy, an explicit feasibility gate, and a defensible separation between development and confirmation.

However, the correction from a single MPC withdrawal to a three-leg withdrawal introduces one new integration question: **whether the recovery state machine can interrupt and resume all three legs, rather than only the MPC-controlled leg.** There is also a small but consequential gap in the Gazebo transfer criterion.

I consider the research architecture accepted. The remaining issues concern execution semantics and validation attribution, not the underlying scientific idea.

## **2. Scores**

| Dimension            | Round 3  | Round 4  | Change    |
| -------------------- | -------- | -------- | --------- |
| Problem Fidelity     | 9.5      | **9.5**  | —         |
| Method Specificity   | 8.0      | **8.5**  | +0.5      |
| Contribution Quality | 8.0      | **8.0**  | —         |
| Frontier Leverage    | 9.0      | **9.0**  | —         |
| Feasibility          | 8.0      | **8.0**  | —         |
| Validation Focus     | 8.0      | **8.5**  | +0.5      |
| Venue Readiness      | 6.5      | **6.5**  | —         |
| **Weighted overall** | **8.30** | **8.45** | **+0.15** |

### **Progress across review rounds**

Round 1

### **6.70**

Round 2

### **7.70**

Round 3

### **8.30**

Round 4

### **8.45**

Improvement since Round 1

# **+1.75 points**

REVISE

## **3. Verification of Round 3 action items**

| Previous action item                               | Round 4 assessment                                         |
| -------------------------------------------------- | ---------------------------------------------------------- |
| Restore normal governor speed request after PAUSED | Resolved                                                   |
| Connect G0 clearance loss to margin eligibility    | Resolved                                                   |
| Confirmation follows the selected method           | Resolved                                                   |
| Target-specific withdrawal completion              | Resolved for the specified hand and base completion checks |
| Confirmatory family-level pass rule                | Resolved                                                   |
| Quantitative Gazebo transfer criterion             | Substantially resolved                                     |
| Report paired outcomes on both fixed denominators  | Resolved                                                   |
| Position the paper for a robotics venue            | Resolved                                                   |

I would not reopen these decisions without contradictory implementation evidence.

## **4. Problem Fidelity — 9.5/10**

**Assessment: The original Problem Anchor is preserved.**

The revised withdrawal procedure remains entirely within the decision layer and reuses the existing motion interfaces.

| Original constraint                      | Round 4 assessment |
| ---------------------------------------- | ------------------ |
| Improve human-oriented delivery behavior | Preserved          |
| Resolve stale-commitment failures        | Directly addressed |
| Learning confined to the governor        | Preserved          |
| Whole-body MPC and Nav2 unchanged        | Preserved          |
| Hard limits unchanged                    | Preserved          |
| Person determines delivery mode          | Preserved          |
| Locked performance thresholds            | Preserved          |
| Simulation-only evaluation               | Preserved          |
| No additional perception or prediction   | Preserved          |

In particular, reusing the existing retreat sequence while retaining the object is consistent with the anchor. It changes when an existing motion procedure is invoked, rather than introducing a new motion controller.

The decision to revalidate STANDOFF at phase boundaries while continuously monitoring OFFER and PLACE is also appropriate given the observed failures.

No change to the Problem Anchor is required.

## **5. Method Specificity — 8.5/10**

The revised method is substantially more implementable than Round 3.

The TCP-target correction eliminates an important ambiguity about the controller interface. Measurement-based completion also avoids dependence on an MPC state transition that might not occur during retargeting.

### **Remaining issue 1 — Interruption of the three-leg withdrawal**

**Priority: CRITICAL**

The revised withdrawal consists of three distinct execution mechanisms:

| Leg        | Execution mechanism           |
| ---------- | ----------------------------- |
| Hand back  | Whole-body MPC                |
| Carry pose | Existing arm-motion procedure |
| Base back  | Existing scripted base leg    |

However, the recovery state machine still responds to an invalid withdrawal destination or timeout primarily by requesting speed scale zero.

The proposal establishes that this pauses the MPC. It does not establish that it also pauses or cancels the carry-pose motion and scripted base leg.

Consider the following sequence:

### **Potential execution inconsistency**

1. **Hand-back leg completes**

   The MPC successfully moves the tool away.
2. **Carry-pose leg completes**

   The arm returns to its existing carry configuration.
3. **Scripted base return begins**

   The robot starts returning to the pre-standoff.
4. **The pre-standoff becomes invalid**

   The monitor requests scale 0 and enters ABORT_WAIT.
5. Does the scripted base leg actually stop?

   Pausing the MPC alone does not establish this behavior.

The same concern applies to an interruption during the carry-pose leg and to restarting the procedure after an incomplete withdrawal.

This is not a request for a new controller. It is a requirement to establish the semantics of the interfaces that already exist.

**Concrete fix:** Give the existing withdrawal procedure an explicit active-leg state and define its completion and cancellation behavior.

```
withdrawal_leg = HAND_BACK | CARRY | BASE_BACKcancel_withdrawal():    # Stop or cancel the currently active leg    # using its existing execution interface.    # Do not bypass the hard layer.
```

Specify the following:

| Leg       | Completion                                | Interruption                             |
| --------- | ----------------------------------------- | ---------------------------------------- |
| HAND_BACK | Fresh measured tool pose within tolerance | Existing governed MPC pause              |
| CARRY     | Existing carry-pose completion condition  | Existing arm-motion cancellation or hold |
| BASE_BACK | Fresh measured base pose within tolerance | Existing base-leg cancellation or hold   |

When recovering from `ABORT_WAIT`, determine the appropriate remaining leg from the measured configuration. Do not blindly restart all three legs if the arm is already in the carry pose.

G0 should verify that the existing execution interfaces support these interruption semantics. This can be incorporated into the planned integration checks rather than becoming another experimental campaign.

If the current code already supports these behaviors, the revision is principally a matter of documenting and testing them.

**I do not require access to the MPC's predicted trajectory, another recovery planner, or a new controller interface.**

## **6. Contribution Quality — 8/10**

**Assessment: One focused dominant contribution.**

The contribution is now appropriately structured around three responsibilities.

**Learned preference**

Where and when to deliver.

Existing MaskablePPO governor

**Revocable commitment contract**

Whether the selected decision remains valid, and what happens when it does not.

Dominant contribution

**Hard limits and motion execution**

Enforce constraints and execute permitted targets.

Unchanged existing components

The three-leg withdrawal should not be presented as an additional contribution. It is simply how the commitment contract is executed on this particular robot.

The most interesting scientific question remains:

> Does the learned governor retain its behavioral advantage after the validity of its decisions is enforced independently of the learned policy?

The matched comparisons can answer this question without requiring a new neural architecture.

The novelty positioning is now defensible, provided the authors do not claim that interruptible commitments themselves are a new concept.

One small interpretation correction: if `stage4_contract` is selected, say that retraining was necessary **under the tested policy families and development procedure**, rather than implying that every possible frozen policy would fail.

No mechanism-level expansion is necessary.

## **7. Frontier Leverage — 9/10**

**Assessment: Appropriate, not old-school or forced.**

The proposal uses learning exactly where its existing empirical results suggest it is useful.

| Technique                       | Reviewer assessment    |
| ------------------------------- | ---------------------- |
| MaskablePPO governor            | Appropriate            |
| Reusing trained weights         | Strong design decision |
| Deterministic validity checking | Appropriate            |
| Conditional retraining          | Appropriate            |
| Whole-body MPC                  | Correctly retained     |
| Learned withdrawal policy       | Unnecessary            |
| Additional reward penalties     | Unnecessary            |
| Human-intent predictor          | Unnecessary            |
| VLM or LLM                      | Unnecessary            |

The training signal remains adequate. The existing reward already accounts for duration, waiting and unsuccessful delivery. These consequences naturally communicate the cost of unnecessary withdrawals if retraining becomes necessary.

There is no demonstrated deficiency that would justify another learned component.

## **8. Feasibility — 8/10**

### **G0 and margin selection: accepted**

The revised empirical margin eligibility rule is correct for the intended purpose.

\\[ m\_{\mathrm{park}}\geq \Delta c\_{\mathrm{G0}}^{\max}+0.02 \\]

This now connects measured withdrawal behavior to the margin-selection procedure.

### **G0 margin eligibility**

Explore the proposed selection rule for mechanisms containing the monitor.

Maximum observed clearance loss

## **20 mm**

0

30

60 mm

Required minimum margin

# **40 mm**

G0 clearance-loss condition

# **Pass**

0 mm candidate

&#x20;Ineligible

30 mm candidate

&#x20;Ineligible

70 mm candidate

&#x20;Eligible

Eligibility is empirical, not a certified safety bound. Other G0 acceptance conditions must also pass.

I accept allowing all three candidate margins for admission-only mechanisms because those mechanisms do not execute withdrawals.

I also accept retaining ineligible margins as development ablations.

### **Remaining feasibility uncertainty**

The reason I have not increased the feasibility score is the newly clarified three-leg withdrawal.

The actual integration risk is now better understood:

- Can the MPC execute the early hand-back?
- Can the existing carry-pose procedure execute while retaining the object?
- Can the scripted base leg return to the pre-standoff?
- Can the active leg be interrupted when the destination becomes invalid?

The first three are covered substantially by the revised G0. The fourth needs the explicit integration semantics described in Section 5.

**Successful G0 results are not required for a READY proposal verdict.** However, G0 must test the behavior on which the proposed state machine actually depends.

I would not require a larger simulator or more training.

## **9. Validation Focus — 8.5/10**

The validation procedure is now disciplined and largely complete.

| Validation requirement                             | Assessment |
| -------------------------------------------------- | ---------- |
| Development separated from confirmation            | Accepted   |
| Exogenous turn timing                              | Accepted   |
| Fixed feasibility denominator                      | Accepted   |
| Identical hand protocol across mechanism ablations | Accepted   |
| Five-seed selection rule                           | Accepted   |
| Smaller-mechanism selection                        | Accepted   |
| Empirical margin eligibility                       | Accepted   |
| Conditional retraining                             | Accepted   |
| Frozen selected configuration                      | Accepted   |
| Original rule version 2 retained                   | Accepted   |
| Paired delivery outcome reporting                  | Accepted   |

The `selected_method` record correctly resolves the inconsistency between development and confirmation identified in Round 3.

### **Remaining issue 2 — Gazebo transfer must establish that the learned part remains useful**

**Priority: IMPORTANT**

The Gazebo transfer criterion requires a negative primary difference against rule version 2 as it is.

However, your dominant contribution concerns whether **learning remains valuable after both deciders receive the same commitment contract.**

Consider these hypothetical results:

### **Illustrative Gazebo result**

Hypothetical values, not experimental results. Lower is better.

Original rule version 2

**30 s**

Gated rule version 2

**19 s**

Gated learned policy

**22 s**

Learned policy vs original rule

−8 s

Learned policy vs gated rule

+3 s

The current transfer criterion could classify this as successful, assuming the other thresholds pass.

But the interpretation would be that the deterministic contract improves performance while the learned policy performs worse than a rule given the same contract.

**Concrete fix:** Separate the two transfer comparisons.

| Comparison                                      | What it establishes                                      |
| ----------------------------------------------- | -------------------------------------------------------- |
| Selected method vs original rule version 2      | Original anchored performance improvement                |
| Selected method vs matched gated rule version 2 | Learned decision advantage survives validity enforcement |

Require the second difference to be negative before claiming that the learned advantage transfers to Gazebo. Apply the corresponding −2 s threshold if claiming full transfer of that advantage.

All three deciders are already included in the 174-episode batch. **No additional Gazebo episodes are necessary.**

### **Minor clarification — Avoid vacuous confirmation of the monitor**

For P-M or P-AM, the current transfer condition says that every requested withdrawal must terminate as RETURNED or ABORTED without a hard-layer stop.

This condition can pass when no withdrawal is requested. It can also pass when every withdrawal aborts.

Neither outcome establishes that autonomous withdrawal and refresh work in the selected method.

Distinguish these outcomes:

| Observed result                             | Permitted interpretation                                         |
| ------------------------------------------- | ---------------------------------------------------------------- |
| Monitor triggers and withdrawal completes   | Autonomous recovery demonstrated                                 |
| Monitor triggers, but all withdrawals abort | Invalidation demonstrated; successful recovery not demonstrated  |
| Monitor never triggers                      | Transfer performance measured; autonomous recovery not exercised |

G0 already demonstrates scripted withdrawal feasibility. The transfer batch should establish whether the selected governor actually uses that mechanism successfully.

This is primarily a qualification of the claim, not a requirement to increase the test set. If P-A is selected, it does not apply.

## **10. Venue Readiness — 6.5/10**

**Priority: IMPORTANT for venue positioning; not a blocker for the method.**

The proposal is a credible robotics research design. Its limitations for NeurIPS, ICML and ICLR remain the same: it does not propose a new general-purpose learning algorithm or theoretical principle.

| Venue     | Potential if executed successfully |
| --------- | ---------------------------------- |
| NeurIPS   | Low                                |
| ICML      | Low                                |
| ICLR      | Low                                |
| ICRA      | Moderate to good                   |
| IROS      | Good                               |
| IEEE RA-L | Moderate to good                   |

The appropriate method-level decision is to retain the current focused contribution rather than adding artificial ML novelty.

For the intended robotics venues, I would assess its proposal readiness at approximately **8/10**, conditional on compelling experimental results.

The simulation-only scope and absence of a new learning algorithm are accepted constraints, not reasons to force additional components.

## **11. Simplification Opportunities**

**NONE.**

The proposal is already sufficiently parsimonious:

- One commitment representation.
- One geometric validity predicate.
- One recovery state machine.
- Existing motion procedures.
- No mandatory additional training.
- A development rule that permits deletion of unnecessary gates.

The three-leg withdrawal is not unnecessary complexity. It reflects the actual execution interfaces of the robot.

Further simplification should be driven by development evidence, not another architectural redesign.

## **12. Modernization Opportunities**

**NONE.**

The existing combination of masked reinforcement learning, deterministic commitment validation and whole-body MPC is appropriate.

Foundation models, diffusion policies, recurrent networks and learned recovery mechanisms would not address the demonstrated bottleneck more directly.

## **13. Drift Warning**

**NONE.**

The original Problem Anchor remains preserved.

The proposal has not drifted into learned whole-body control, perception, human-intent prediction, safety certification or a different delivery task.

## **14. Remaining action items**

### **Final revision checklist**

0/2 completed

Complete three-leg interruption semantics

CRITICAL

Specify cancellation, completion and recovery for HAND_BACK, CARRY and BASE_BACK. Verify the existing interfaces in G0.

Correct the Gazebo transfer attribution

IMPORTANT

Require improvement against the matched gated rule before claiming that the learned advantage transfers. Qualify whether autonomous withdrawal was actually exercised and completed.

Neither action requires additional neural networks, reward terms, policy observations, training families or a larger confirmatory benchmark.

## **15. Final verdict**

Round 4 verdict

# **REVISE**

# **8.45/10**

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

Round 3 revisions

Resolved

Execution contract

One remaining issue

Validation contract

One remaining issue

**The research idea itself is READY. The complete experimental proposal is narrowly REVISE under your strict verdict rule.**

Had the withdrawal remained a single MPC-controlled action, I would likely have issued READY in this round. The executor's correction is beneficial, but it exposes an execution-interface question that did not exist in the previous description.

I would approve implementation and G0 preparation immediately. I would not recommend another round of research ideation or architectural refinement.

My assessment is based on the supplied proposal and reported code findings, not independent repository inspection, experimental reproduction or a new literature search. The actual cancellation capabilities of the existing arm and base procedures remain unverified.

Once those capabilities are specified and the Gazebo transfer criterion distinguishes the contract's benefit from the learned governor's benefit, I see no remaining proposal-level reason to withhold READY.
````

</details>
