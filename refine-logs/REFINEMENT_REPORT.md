# Refinement Report

**Problem**: learned handover governor above a whole-body MPC; violations when the person turns after the decision
**Initial approach**: RL governor with three added gates
**Date**: 2026-12-02
**Rounds**: 5 / 5
**Final score**: 8.65 / 10
**Final verdict**: READY

## Problem Anchor

Unchanged since round 0; the full text is in `FINAL_PROPOSAL.md`.

## Output files

- Review summary: `refine-logs/REVIEW_SUMMARY.md`
- Final proposal: `refine-logs/FINAL_PROPOSAL.md`
- Rounds: `refine-logs/round-0-initial-proposal.md`, `round-N-review.md` (1 to 5),
  `round-N-refinement.md` (1 to 4)
- Traces: `.aris/traces/research-refine/2026-12-02_run01/`

## Score evolution

| Round | Problem Fidelity | Method Specificity | Contribution Quality | Frontier Leverage | Feasibility | Validation Focus | Venue Readiness | Overall | Verdict |
|-------|------------------|--------------------|----------------------|-------------------|-------------|------------------|-----------------|---------|---------|
| 1 | 8 | 6 | 6 | 9 | 6 | 6 | 5 | 6.70 | REVISE |
| 2 | 9 | 7 | 7.5 | 9 | 7 | 7.5 | 6 | 7.70 | REVISE |
| 3 | 9.5 | 8 | 8 | 9 | 8 | 8 | 6.5 | 8.30 | REVISE |
| 4 | 9.5 | 8.5 | 8 | 9 | 8 | 8.5 | 6.5 | 8.45 | REVISE |
| 5 | 9.5 | 9 | 8 | 9 | 8.5 | 9 | 6.5 | 8.65 | READY |

## Round-by-round review record

| Round | Main reviewer concerns | What was changed | Result |
|-------|------------------------|------------------|--------|
| 1 | three gates, mixed offer rule, reused test sets, policy-dependent turn | one contract, hand-mode protocol, new sets, exogenous turn | partly resolved |
| 2 | delayed response, soft G0, undefined recovery, confounded ablations | immediate withdrawal, G0 acceptance, state machine, four conditions, conditional retraining | partly resolved |
| 3 | pause never undone, margin not tied to G0, confirmation fixed to one outcome | one withdrawal procedure, margin eligibility, `selected_method` | resolved |
| 4 | interruption of three legs, transfer attribution | per-leg semantics from the code, two transfer statements | resolved |
| 5 | none | two interpretation notes | READY |

## Final proposal snapshot

- Thesis: a learned handover governor can keep its advantage over fixed rules when the person
  changes after the decision, if its long-running decisions are revocable commitments enforced
  outside the policy.
- Mechanism: one predicate (`valid`) with one margin; admission in the action mask; a
  continuation state machine that withdraws along the baseline's own retreat (hand back, carry
  pose, base back) or aborts; the hard layer unchanged.
- Order: G0 in Gazebo (16 episodes, go or no-go), calibration, development on a new set D with
  frozen weights first, freeze, confirmation on sets C and C_turn once, Gazebo transfer
  (174 episodes).
- No new network, reward term or observation. Retraining only if every frozen family fails.

## Method evolution highlights

1. Three gates became one commitment contract shared by every decider.
2. The withdrawal moved from "retarget the MPC to the pre-standoff" to the retreat sequence the
   code already has, with stated completion and interruption for each leg.
3. Retraining went from mandatory to a branch taken only when frozen weights fail.

## Pushback / drift log

| Round | Reviewer said | Author response | Outcome |
|-------|---------------|-----------------|---------|
| 1 to 5 | no drift reported; no suggestion to add a foundation-model component | nothing rejected | accepted |
| 3, 4 | (not from the reviewer) the executor found in the code that the withdrawal and its legs were described wrongly | corrected in the proposal and reported to the reviewer | accepted |

## Remaining weaknesses

- Nothing was run in this skill: no training, no Gazebo. Every "expected evidence" is a
  prediction.
- G0 may fail; then the method as written stops, and the next step is the user's decision.
- The carry-pose motion's cancellation was not verified; the contract does not rely on it.
- The reviewer's citations (round 1) are unverified.
- Decisions left to the user: handling the turn in the decision layer; the hand-mode protocol
  as the offer rule; choosing the family on set D; keeping the speed scale out of the policy;
  the sofa after the two claims; what to do if G0 fails.

## Raw reviewer responses

Verbatim in the `<details>` block of each `round-N-review.md`.

## Next steps

READY: `/experiment-plan` for the run order and budget, starting with G0.
