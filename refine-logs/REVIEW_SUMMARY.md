# Review Summary

**Problem**: a learned decision layer ("governor") above an unchanged whole-body MPC must
deliver an object to a seated person better than fixed rules, without more stop-distance
violations than rule version 2 when the person turns after the decision.
**Initial approach**: an RL governor above the MPC, with three separate gates added after
Stage 3 (round 0).
**Date**: 2026-12-02
**Rounds**: 5 / 5
**Final score**: 8.65 / 10
**Final verdict**: READY
**Reviewer**: manual route (`mcp__manual-review__review`, thread `7a5a6743df4b`); the model
reports itself as GPT-6.2; the executor was claude-fable-5-2. The reviewer could not read
files, did not inspect the code and did not search the literature.

## Problem Anchor

See `FINAL_PROPOSAL.md`, section "Problem Anchor" (unchanged since round 0).

## Round-by-round resolution log

| Round | Main reviewer concerns | What this round changed | Solved? | Remaining risk |
|-------|------------------------|-------------------------|---------|----------------|
| 1 | Three gates read as three patches; the offer rule mixed the policy's choice with the hand's; test sets reused; the turn depended on the policy | One predicate and one contract; the hand-mode protocol; new sets D, C, C_turn; an exogenous turn | partly | recovery path undefined |
| 2 | `invalid_hold` delayed the response; G0 was not a real gate; recovery unspecified; ablations confounded; retraining mandatory | Withdrawal on the first invalid poll; G0 with acceptance conditions; a state machine; four mechanism conditions; conditional retraining | partly | pause was never undone |
| 3 | The speed request was not restored after a pause; G0's clearance loss did not limit the margin; confirmation assumed one outcome of development | One withdrawal procedure; margin eligibility from G0; a frozen `selected_method` record; the withdrawal corrected to the baseline's retreat sequence (found in the code) | yes | three legs, three executors |
| 4 | How each of the three legs is interrupted; the Gazebo criterion could credit the contract's gain to the learned part | Per-leg completion and interruption from the code; two separate transfer statements; whether the monitor was exercised | yes | carry-pose motion not cancellable (G0 checks it) |
| 5 | none at the proposal level | two interpretation notes folded into the final proposal | yes | G0 itself |

## Overall evolution

- The method became concrete by moving from three gates to one commitment record, one validity
  predicate, one margin and one state machine, and then by tying each transition to code that
  exists.
- The contribution narrowed to one question: does the learned advantage survive when validity
  is enforced outside the policy, and does it need retraining.
- Removed: `invalid_hold`, a separate retraining claim, the automatic fallback when G0 fails,
  mandatory retraining.
- No modernization was asked for or added: the reviewer judged a VLM, an LLM, a diffusion
  policy or an intent predictor unnecessary in every round.
- No drift in any round. No reviewer suggestion was rejected.

## Final status

- Anchor status: preserved.
- Focus status: tight (one dominant contribution, none supporting).
- Modernity status: appropriately conservative.
- Strongest parts: the G0 go or no-go gate before any training; frozen weights tried first;
  matched comparisons that separate the contract's effect from the learned part's.
- Remaining weaknesses: nothing has been run; G0 can fail; the carry-pose motion cannot be
  cancelled by the contract; venue readiness 6.5 under a general ML standard (the reviewer
  puts it at about 8.5 for a robotics venue, results permitting); the reviewer's citations are
  unverified; the reviewer saw only what was inlined.
