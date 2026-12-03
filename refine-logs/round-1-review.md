# Round 1 Review

- Route: `manual` (user request, 2026-12-02), tool `mcp__manual-review__review`, thread `7a5a6743df4b`.
- Reported reviewer model: `GPT-6.2` (first line of the response). Executor: `claude-fable-5-2`.
  Families differ (OpenAI against Anthropic), as far as a self-reported model line can show.
- Input: the full text of `round-0-initial-proposal.md`, inlined (this route cannot read files),
  with the skill's rubric unchanged.

## Parsed

| Dimension | Score |
|---|---|
| Problem Fidelity | 8 |
| Method Specificity | 6 |
| Contribution Quality | 6 |
| Frontier Leverage | 9 |
| Feasibility | 6 |
| Validation Focus | 6 |
| Venue Readiness | 5 |
| **Overall** | **6.70** |

**Verdict:** REVISE. **Drift warning:** localized, G-hand only (the policy can still choose
between OFFER and PLACE while both are valid).

Action items, by the reviewer's priority:

1. CRITICAL (method): endpoint validity is not execution validity. Replace the Boolean reach
   check with a monitor that returns CONTINUE, WITHDRAW or ABORT; define the behaviour under
   the threshold; specify the commitment lifecycle (turn during APPROACH, hand retracted after
   OFFER, withdrawal target no longer valid, when a withdrawal counts as completed).
2. CRITICAL (feasibility): check the MPC withdrawal in Gazebo before any training; `m_park` =
   0.07 m is an observed maximum, not a bound; check clearance and withdrawal timing between
   the two simulators on a small development batch first.
3. CRITICAL (validation): choosing the family on sets C and C_turn makes them selection sets;
   the turn time must not depend on the decider; the feasibility denominator must be
   policy-independent; Gazebo needs ungated rule version 2 as the locked reference.
4. IMPORTANT (contribution): the novelty is overstated against options and interruption
   (Sutton, Precup and Singh 1999), durative-action conditions (PDDL2.1), shielding, and
   reactive mobile handover (Meng et al. 2024; on-the-go handovers, RO-MAN 2022). Frame it as
   the separation of learned preference, commitment validity and unchanged hard limits, and as
   the question whether the learned gain survives independent invalidation.
5. IMPORTANT (venue): robotics venue, not NeurIPS/ICML/ICLR; claim prespecified behavioural
   measures, not measured human comfort.
6. Drift fix: make the delivery mode a deterministic function of the measured hand and a
   timeout protocol; never expose OFFER and PLACE as valid together.

Simplifications offered: merge G-fresh and G-turn into one phase-aware predicate family;
evaluate frozen weights before retraining; demote the evaluation protocol from a contribution
to infrastructure. Modernization: NONE.

The citations the reviewer names (Sutton, Precup and Singh 1999; Fox and Long 2003; Alshiekh
et al. 2018; a 2025 shielding review; Meng et al. 2024; the RO-MAN 2022 on-the-go handover
paper) were not checked by the executor. They must be verified before they enter any paper.

## Raw response

<details>
<summary>Full reviewer response, as returned by the tool</summary>

```
Reviewer-Model: GPT-6.2
Research Proposal Review
Executive assessment
Preliminary verdict: REVISE — retain the central mechanism, but correct the commitment and withdrawal semantics before training.

The proposal identifies a genuine, experimentally observed failure rather than inventing a new problem to justify another learning architecture. The diagnosis of stale commitments is convincing, and the decision to introduce validity gates rather than another neural network is appropriate.

However, there are three fundamental weaknesses:
- The proposed gates monitor predicted endpoint validity, but do not yet establish whether withdrawing from an invalid commitment is executable before a violation occurs.
- G-hand does not actually return the handover-versus-placement decision exclusively to the person, contradicting an explicit non-goal.
- The novelty argument overstates the distinction from existing work on interruptible actions, runtime monitoring, and reactive robot execution.
I would retain the learned governor, MaskablePPO, unchanged MPC, unchanged reward, and external hard-limit layer. I would not introduce a VLM, intent predictor, recurrent policy, or new RL algorithm.

The research direction is sound. The remaining question is whether the proposed implementation and evaluation can establish a contribution beyond conventional reactive execution.
1. Evaluation scores
Dimension	Score	Weight	Weighted score
Problem Fidelity	8/10	15%	1.20
Method Specificity	6/10	25%	1.50
Contribution Quality	6/10	25%	1.50
Frontier Leverage	9/10	15%	1.35
Feasibility	6/10	10%	0.60
Validation Focus	6/10	5%	0.30
Venue Readiness	5/10	5%	0.25
Overall	6.70/10	100%	6.70

6.70 / 10

REVISE


Problem Fidelity




8/10

Method Specificity




6/10

Contribution Quality




6/10

Frontier Leverage




9/10

Feasibility




6/10

Validation Focus




6/10

Venue Readiness




5/10


2. Detailed evaluation
2.1. Problem Fidelity — 8/10
The proposal remains well aligned with the original problem.

The strongest aspect is the causal diagnosis of the 13 violation episodes. The authors have identified two distinct manifestations of the same underlying problem:
Failure	Observed episodes	Proposed intervention
Standoff becomes stale during transit	6	G-fresh
Commitment becomes stale during reach	7	G-turn

This is a substantially better research starting point than arbitrarily modifying the PPO reward or increasing network capacity.

However, G-hand introduces a localized contradiction.

According to its current definition:
Measured situation	OFFER	PLACE, if table exists
Hand extended	Allowed	Allowed
Hand not extended, wait 3–12 s	Blocked	Allowed
Hand not extended, wait ≥12 s	Allowed	Allowed

Consequently, the learned policy can still choose between handover and placement. The person's hand does not exclusively determine the mode.

The appropriate correction is to make delivery mode a deterministic function of the person's measured hand state and an explicitly agreed timeout protocol. Preserve both action indices for compatibility with existing trained weights, but never expose both as simultaneously valid choices.

The policy should decide where and when to deliver, not which delivery mode the person receives.

Leaving speed scaling outside the policy is acceptable. Returning it to the learned action space would unnecessarily expand the contribution.
2.2. Method Specificity — 6/10
Priority: CRITICAL

The architecture, observation dimensions, action space, reward, training budget, and implementation interfaces are sufficiently concrete. Nevertheless, the central withdrawal mechanism is incomplete.
Weakness A: Endpoint validity is not execution validity
The current predicate is essentially:
\[
V_{\mathrm{park}}(t)
=
\mathbf{1}
\left[
c_{\mathrm{park}}(t)
\geq d_{\mathrm{stop}}+m_{\mathrm{park}}
\right].
\]

This evaluates the predicted terminal configuration. It does not establish that the robot can withdraw before encountering an invalid intermediate configuration.
The missing part of the mechanism
Conceptual illustration: invalidating the endpoint does not automatically establish the feasibility of the return motion.
The proposal must distinguish three situations:
- The current commitment remains valid.
- The commitment is invalid, but withdrawal is still executable under the existing hard limits.
- The commitment is invalid and withdrawal cannot be executed under the existing hard limits.
The current G-turn implementation covers only part of the second situation.

Specifically, the condition:
while the measured clearance is still at least \(d_{\mathrm{stop}}+m_{\mathrm{park}}\)

leaves the behavior below that threshold unspecified.
Concrete method-level fix
Replace the Boolean-only reach interface with a three-outcome commitment monitor:
monitor_commitment(    commitment,    person_measured,    robot_state,    scene) -> CONTINUE | WITHDRAW | ABORT



The outcomes have distinct semantics:
Outcome	Execution
CONTINUE	Maintain the existing target
WITHDRAW	Request a feasible return target through the existing interface
ABORT	Invoke the existing stop or pause mechanism and record the episode outcome without overriding the hard layer

Withdrawal must be validated using the available geometry, existing trajectory information where accessible, and measured response latency.

This does not require a new MPC, a new network, or a formal safety guarantee.
Weakness B: The commitment lifecycle is not fully specified
The thesis claims continuous validity checking, but the implementation contains separate checks at OFFER/PLACE selection and during the reach.

What happens when the person turns during APPROACH, before the next decision?

What happens when the person retracts their hand after OFFER begins?

What happens when the withdrawal target is itself no longer valid?

These cases require a unified commitment lifecycle, not additional independent modules.
Recommended commitment lifecycle
The learned policy remains the selector. The commitment monitor owns invalidation and recovery.
Specify when monitoring starts, when it ends, which predicates apply to each phase, and when a withdrawal has actually completed. Returning to the decision state must occur after the MPC acknowledges and executes the withdrawal, not merely after publishing a new target.
2.3. Contribution Quality — 6/10
Priority: IMPORTANT

There is one coherent contribution, which is good. However, the claimed mechanism-level novelty is weaker than the proposal suggests.

I checked several relevant precedents.
Prior work	Relevant overlap
Sutton, Precup and Singh, Between MDPs and Semi-MDPs (1999)	Temporally extended RL actions can be interrupted during execution.  bibbase.org+1
Fox and Long, PDDL2.1 (2003)	Durative actions have conditions that must remain valid throughout execution.  CMU School of Computer Science
Alshiekh et al., Safe Reinforcement Learning via Shielding, AAAI (2018)	External reactive mechanisms monitor and constrain learned actions.  ML Anthology
Shields for Safe Reinforcement Learning (2025)	Reviews runtime enforcement, action correction and limitations of model-based shields.  DOI
Meng et al., Fast and Comfortable Robot-to-Human Handover for Mobile Cooperation Robot System (2024)	Mobile manipulation with handover execution that adapts to changes in human movement.  ScienceDirect
On-The-Go Robot-to-Human Handovers with a Mobile Manipulator, RO-MAN (2022)	Reactive coordinated base-and-arm execution for human handovers.  IEEE Xplore

These works do not establish that your exact architecture has already been published. They do establish that maintaining action validity and interrupting ongoing execution are not new general principles.

The statement that earlier handover work never considers a person changing after a decision is too broad.
Concrete method-level fix
Frame the contribution around the specific separation of responsibilities:
\[
\underbrace{\pi_\theta(a\mid s)}_{\text{Learned preference}}
\quad+\quad
\underbrace{V(a,s_t)}_{\text{Commitment validity}}
\quad+\quad
\underbrace{\mathcal{H}}_{\text{Unchanged hard limits}}.
\]

The interesting research question is not whether stale actions can be interrupted. It is whether the learned human-aware decision advantage survives when stale commitments are invalidated independently of the policy.

The paper should establish:
Research question	Necessary comparison
Do the gates address the observed failures?	Same learned weights, ungated versus gated
Does learning remain useful?	Gated rules versus gated learned policy
Is retraining necessary?	Frozen weights versus retrained weights under identical gates
Does the intervention survive dynamics?	Kinematic simulator versus Gazebo

These comparisons are mostly already proposed. The novelty improvement requires sharper attribution, not a larger experimental suite.

A finding that frozen weights retain their advantage after deterministic validity enforcement could be more interesting than another successful PPO training run.
2.4. Frontier Leverage — 9/10
The selected learning technology is appropriate.
Candidate technique	Suitability
MaskablePPO	High
Learned governor above MPC	High
Recurrent RL	Unnecessary at present
VLM-based posture interpretation	Unnecessary
Human-intent prediction model	Unnecessary
Diffusion policy	Misaligned with the problem
End-to-end whole-body RL	Violates the Problem Anchor

The problem is not that the policy lacks perceptual understanding. The person has already turned, the turn is observable, and the robot continues executing an obsolete decision.

Increasing the sophistication of the learned model would address the wrong bottleneck.

This is an appropriate example of combining learning with conventional control and deterministic execution constraints. Foundation models do not need to be part of every modern robotics contribution.
2.5. Feasibility — 6/10
Priority: CRITICAL

Computational feasibility is excellent. The uncertainty concerns execution feasibility and simulator fidelity.
Weakness A: MPC withdrawal is the core mechanism, but its feasibility is unverified
The proposal assumes that either:
- The MPC accepts new targets during TRACKING.
- The MPC can be paused, retargeted and resumed.
Neither behavior is established by the supplied evidence.

The second alternative is not automatically equivalent to a successful withdrawal. Pausing may leave the robot in a configuration from which the new target is infeasible, or resuming may cause discontinuous behavior.

Concrete fix: Move the MPC withdrawal integration check before any new policy training.

Use the existing failure scenarios for development and establish target acceptance, time to actual response, withdrawal completion, minimum clearance during withdrawal, and whether the existing hard layer interrupts recovery.

If neither target-switching route works, the proposed mechanism is not implementable under the unchanged-MPC constraint.
Weakness B: The park margin is not a validated error bound
The 70 mm margin is the maximum previously observed simulator discrepancy, not an established bound on future discrepancies.
Spatial quantities reported in the proposal
Hard stop distance

150 mm




Maximum park discrepancy

70 mm




Mean park discrepancy

19 mm




Largest reported failure margin

17 mm





Proposed commitment clearance threshold
220 mm


The largest reported park discrepancy is over four times the largest reported failure margin.

Therefore, the existing simulator fidelity gate cannot establish fidelity for the particular phenomenon under investigation. Good agreement on episode outcomes and duration does not establish millimetre-level clearance fidelity.

The 70 mm margin is acceptable as a predetermined experimental parameter. It is not acceptable as evidence of guaranteed clearance.

Concrete fix: Retain the three proposed margin values, but validate minimum clearance, withdrawal timing and recovery outcomes between the simulators on a small development batch before training.

There is no need to build a more sophisticated simulator unless this targeted fidelity check fails.
2.6. Validation Focus — 6/10
Priority: CRITICAL

The evaluation is largely well focused. Nevertheless, three methodological issues could invalidate the central conclusions.
A. Test-set reuse through policy selection
The proposal states that the trained family will be carried forward if it beats the existing weights. If that decision is made using sets C and C_turn, those sets become selection sets.

Checksumming the readings does not prevent test-set contamination.

The simplest correction is:
Development data — A, B or a new development split
Debug gates, compare frozen and retrained weights, select the final family.

Freeze implementation and policy selection
Freeze weights, margins, thresholds and evaluation rules.

Untouched C, C_turn and out-of-distribution timing sets
Final confirmatory evaluation without further method selection.

Gazebo transfer evaluation
Predetermined policies and conditions.

Alternatively, report every family on C and C_turn as a prespecified comparison, without selecting the winner and presenting its score as an independent confirmation.
B. Turn timing depends on policy behavior
The proposed timing distribution is:
\[
t_{\mathrm{turn}}\sim
U(t_{\mathrm{standoff}},t_{\mathrm{reach\_end}}).
\]

However, the end of the reach depends on the policy and may itself change because the person turns.

Consequently, different policies may experience different human behavior even under nominally paired conditions.

This is particularly problematic because waiting time and commitment duration are optimized by the governor.

Concrete fix: Generate the person's turn trajectory before the episode, using an exogenous reference time shared across deciders.

Use a fixed episode clock or a common scripted trigger with presampled offsets. Do not resample turn timing according to when an individual policy finishes reaching.

C_turn can remain a turn-enriched test set, but it is not automatically an out-of-distribution timing test if it uses the training timing law.
C. Feasibility and non-delivery can mask failure
A conservative gate could eliminate violation episodes simply by rejecting difficult delivery attempts.

The proposal partially addresses this with no_standoff and feasibility-share reporting, but the denominator must be fixed independently of the policy.

Otherwise, the following misleading outcome becomes possible:
Illustrative result	Ungated	Gated
Episodes	1,000	1,000
Episodes classified as feasible	900	500
Successful deliveries	810	450
Success among classified feasible	90%	90%
Stop-distance violations	5	0

The apparent success rate is unchanged, but 360 fewer deliveries occur.

Concrete fix: Use the same policy-independent feasibility classification for all deciders. Preserve the locked primary metric and explicitly document how non-delivery episodes enter its calculation.

Additionally, the Gazebo batch should include the original ungated rule version 2 as the locked reference on the same critical conditions. Comparing only gated rule version 2 with the gated policy cannot establish the original non-inferiority criterion against the unchanged baseline.

This can be achieved by reallocating part of the existing Gazebo budget rather than substantially enlarging it.
2.7. Venue Readiness — 5/10
Priority: IMPORTANT

There is a mismatch between the requested top-tier ML review standard and the robotics venue assumed in the proposal.
Venue	Potential if successfully executed
NeurIPS	Low
ICML	Low
ICLR	Low
ICRA	Moderate
IROS	Moderate to good
IEEE RA-L	Moderate

The current work does not introduce a new learning algorithm, representation-learning principle, optimization method or general theoretical result.

Its strongest contribution is an experimentally grounded robotics finding about the interaction between learning, long-duration commitments and classical control.

Concrete fix: Define the contribution as an execution contract for temporally extended decisions above an unchanged controller, and use matched comparisons to demonstrate that learned decision quality and execution validity can be separated.

For a robotics venue, that is a coherent contribution if the empirical result is sufficiently compelling.

Making this a NeurIPS or ICML paper by adding a new RL algorithm would likely cause problem drift. I would not recommend doing so merely to improve venue prestige.

Also, since the evaluation is simulation-only without human participants, the claim must remain an improvement in the prespecified human-oriented behavioral measures, rather than experimentally established subjective human comfort.
3. Recommended minimal method revision
I would preserve almost the entire existing architecture while consolidating the new predicates into a single commitment-validation mechanism.
Recommended architecture

Revised contribution

Reused components

The core distinction should be between admission validity and continuation validity.

At the time of commitment \(t_0\):
\[
a_{t_0}\sim
\pi_\theta(a\mid s_{t_0},M_{t_0}),
\]

where
\[
M_{t_0}(a)=V_{\mathrm{admit}}(a,s_{t_0}).
\]

During execution:
\[
u_t=
\begin{cases}
\mathrm{CONTINUE},
& V_{\mathrm{continue}}=1,\\
\mathrm{WITHDRAW},
& V_{\mathrm{continue}}=0,\ R_t=1,\\
\mathrm{ABORT},
& V_{\mathrm{continue}}=0,\ R_t=0.
\end{cases}
\]

Here, \(R_t\) denotes whether the existing controller can execute the withdrawal under the current constraints. This must be an operationally specified check, not an assumed guarantee.

There is no need to learn \(V\) or \(R_t\) for the anchored problem.

The gates should be deterministic, and the reward should remain unchanged.
4. Simplification Opportunities
Three opportunities identified.

1. Merge G-fresh and G-turn into one phase-aware predicate family. They are applications of the same commitment-validity principle at different execution times. Retain their separate ablations, but avoid presenting them as independent contributions.

2. Evaluate existing frozen policies before retraining. The proposal already contains evidence that training with the previous offer lock did not outperform applying it to existing weights. If frozen weights pass the development criteria with the new gates, omit the additional training stage from the final method.

3. Demote the simulator and evaluation protocol from supporting contribution to experimental infrastructure. A fidelity-gated simulator is valuable, but this paper does not need a second contribution. Make the entire narrative about learned decisions under revocable commitments.
5. Modernization Opportunities
NONE.

Masked RL, deterministic runtime monitoring and whole-body MPC are appropriate tools for this problem.

A VLM, diffusion policy, transformer governor or intent-prediction model would increase complexity without addressing the observed causal failure.
6. Drift Warning
LOCALIZED DRIFT — G-hand only.

The overall proposal preserves the Problem Anchor. However, allowing OFFER and PLACE simultaneously makes the policy responsible for choosing the delivery mode, which was explicitly excluded from the original problem.

Correct this by giving the person-state protocol exclusive authority over delivery mode.

The following changes would also constitute drift and should not be introduced:
- Replacing whole-body MPC with learned control.
- Learning a new hard-stop threshold.
- Expanding the work into perception or human-intent prediction.
- Adding real-robot experiments or a user study as mandatory conditions for the current simulation-specific claim.
7. Recommended execution order
The proposal should change the order of experimentation so that cheap engineering checks resolve the highest-risk assumptions first.
1. Resolve commitment semantics
   
   Correct G-hand and specify admission, continuation, withdrawal and abort conditions.
2. Verify withdrawal in Gazebo
   
   Establish that the existing MPC can actually execute the target change and recovery under the unchanged hard limits.
3. Replay the 13 known failures
   
   Use these as development cases, not confirmatory evidence. Determine whether the corresponding gates causally prevent the failures.
4. Evaluate frozen policy weights with gates
   
   Establish whether the existing learned advantage survives the intervention.
5. Retrain only if necessary
   
   Use development results to determine whether retraining earns its additional complexity.
6. Freeze the method
   
   Lock the selected family, timing distributions, metric definitions and margins.
7. Run untouched confirmatory evaluations
   
   Evaluate the locked criteria and Gazebo transfer without further selection.
8. Final verdict
REVISE

6.70/10


Keep

 The original problem and failure diagnosis

 The learned governor above unchanged MPC

 Deterministic commitment validity

 Existing reward and policy architecture

Resolve before proceeding

 Executable withdrawal and abort semantics

 MPC target-switching feasibility

 Exclusive human authority over delivery mode

 Policy-independent timing and feasibility

 Separation of policy selection and final testing

 More defensible novelty positioning

Recommended revised thesis
A learned handover governor can retain its advantage over fixed decision rules under changing human configurations when its temporally extended decisions are treated as revocable commitments, with deterministic admission, continuation and withdrawal conditions enforced independently of the learned policy and above an unchanged whole-body controller.

This thesis is focused, implementable once the withdrawal interface is verified, and does not overclaim algorithmic novelty or safety.

The most scientifically interesting possible result is that learning improves the quality of the robot's decisions, while deterministic commitment validation prevents those decisions from becoming obsolete during execution — without requiring additional learning.

My review is based on the supplied proposal and a targeted literature check, not an inspection of the implementation or independent reproduction of its reported experiments. I would advance this proposal toward a robotics venue after the critical revisions, but I would not authorize the confirmatory experiment batch in its current form.
```

</details>
