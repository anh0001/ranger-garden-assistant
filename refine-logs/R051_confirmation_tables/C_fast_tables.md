# Stage 4 on set C_fast, in the kinematic simulator

15 runs. Every number is in the kinematic simulator. A P-M or P-AM number selects the monitor candidate for Gazebo and is never a claim (amendment of 2026-12-05). The rules are R014_PRESTATED.md's.

Margin eligibility: the monitor needs m_park >= dc_G0_max + 0.02 m, dc_G0_max = 0.009 m (the 36 Gazebo withdrawals of the driver after plan item 31; G0 and G0b failed, G0b's episode 4 is the deviation D1's). Reported only: the monitor candidate under G0's own 0.0195 m (the driver before item 31), under which only 0.07 m is eligible.

## Runs

| decider | mechanism | m_park | timing | n | stopped | violation ep. | success on feasible | deliveries / all | primary vs rule2 (s) | primary vs rule2 same contract (s) | only mine / only rule2, feasible | the same, hand extends | withdrawals / ep. | withdrawals, no turn | violation ep., turning |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| rule2 | P-A | 0 |  | 1000 | 4 | 6 | 0.838 | 0.53 | 0.0064 |  | 0 / 0.00492 | 0 / 0.00556 | 0 | 0 | 6 |
| rule2 | P0 | 0 |  | 1000 | 4 | 10 | 0.836 | 0.533 | 0 |  | 0 / 0 | 0 / 0 | 0 | 0 | 10 |
| rule2 | off | 0 |  | 1000 | 4 | 10 | 0.836 | 0.533 | 0 |  |  |  | 0 | 0 | 10 |
| rule3 | P-A | 0 |  | 1000 | 5 | 8 | 0.831 | 0.522 | -2.59 | -2.59 | 0 / 0.00984 | 0 / 0.00556 | 0 | 0 | 8 |
| rule4 | P-A | 0 |  | 1000 | 4 | 7 | 0.836 | 0.529 | -2.35 | -2.36 | 0 / 0.00492 | 0 / 0.00556 | 0 | 0 | 7 |
| stage1_seed0 | P-A | 0 |  | 1000 | 0 | 1 | 0.839 | 0.528 | -7.26 | -7.27 | 0.0344 / 0.0393 | 0.0167 / 0.0167 | 0 | 0 | 1 |
| stage1_seed0 | P0 | 0 |  | 1000 | 0 | 1 | 0.846 | 0.532 | -7.18 | -7.18 | 0.0361 / 0.0344 | 0.0185 / 0.0111 | 0 | 0 | 1 |
| stage1_seed1 | P-A | 0 |  | 1000 | 0 | 1 | 0.826 | 0.518 | -8.31 | -8.31 | 0.0197 / 0.0377 | 0.0111 / 0.013 | 0 | 0 | 1 |
| stage1_seed1 | P0 | 0 |  | 1000 | 0 | 1 | 0.83 | 0.52 | -8.28 | -8.28 | 0.0213 / 0.0361 | 0.013 / 0.0111 | 0 | 0 | 1 |
| stage1_seed2 | P-A | 0 |  | 1000 | 0 | 1 | 0.815 | 0.5 | -7.31 | -7.31 | 0.0164 / 0.0459 | 0.0167 / 0.0222 | 0 | 0 | 1 |
| stage1_seed2 | P0 | 0 |  | 1000 | 0 | 1 | 0.821 | 0.504 | -7.23 | -7.23 | 0.018 / 0.041 | 0.0185 / 0.0167 | 0 | 0 | 1 |
| stage1_seed3 | P-A | 0 |  | 1000 | 1 | 2 | 0.833 | 0.521 | -7.48 | -7.49 | 0.023 / 0.0344 | 0.013 / 0.0111 | 0 | 0 | 2 |
| stage1_seed3 | P0 | 0 |  | 1000 | 1 | 5 | 0.834 | 0.525 | -7.45 | -7.45 | 0.0246 / 0.0295 | 0.0148 / 0.00556 | 0 | 0 | 5 |
| stage1_seed4 | P-A | 0 |  | 1000 | 0 | 1 | 0.811 | 0.501 | -8.49 | -8.49 | 0.018 / 0.0508 | 0.0167 / 0.013 | 0 | 0 | 1 |
| stage1_seed4 | P0 | 0 |  | 1000 | 0 | 1 | 0.818 | 0.505 | -8.42 | -8.42 | 0.0197 / 0.0459 | 0.0185 / 0.00741 | 0 | 0 | 1 |

## The family pass rule

Each cell: the mean over the seeds, then how many seeds hold (of 5); x: the mean does not hold. A criterion holds for the family when the mean holds and at least 4 seeds do.

| family | mechanism | m_park | timing | eligible | stopped | violations | primary vs rule2 | primary vs rule2 same contract | success | passes | note |
|---|---|---|---|---|---|---|---|---|---|---|---|
| stage1 | P-A | 0 |  | yes | 0.2 (5/5) | 1.2 (5/5) | -7.77 (5/5) | -7.77 (5/5) | -0.0111 (5/5) | yes |  |
| stage1 | P0 | 0 |  | yes | 0.2 (5/5) | 1.8 (5/5) | -7.71 (5/5) | -7.71 (5/5) | -0.00623 (5/5) | yes |  |

## Confirmation readings (R021)

The frozen method: stage1 under P-A at m_park 0.

- Claim 1, the family pass rule: passes; stopped 0.2 (5/5); violations 1.2 (5/5); primary vs rule2 -7.77 (5/5); primary vs rule2 same contract -7.77 (5/5); success -0.0111 (5/5).
- A1 against rule2 under the same contract: mean -7.77 s [-7.27, -8.31, -7.31, -7.49, -8.49], 5/5 at most -2 s: holds.
- A1 against rule3 under the same contract: mean -5.16 s [-4.67, -5.7, -4.67, -4.88, -5.88], 5/5 at most -2 s: holds.
- A1 against rule4 under the same contract: mean -5.39 s [-4.87, -5.93, -4.91, -5.11, -6.11], 5/5 at most -2 s: holds.
- A3: P0 passes the family pass rule; mean violation episodes P0 1.8, P-A 1.2, rule version 2 as it is 10.
- Robust (Stage 1b's rules against rule version 2 as it is): rule 1 (primary vs rule2) mean -7.77, 5/5, holds; rule 2 (success) mean -0.0111, 5/5, holds; rule 3 (stopped) mean 0.2, 5/5, holds: robust.

## Selection

```json
{
  "set": "C_fast",
  "rules": "R014_PRESTATED.md",
  "branch": "selected",
  "method": {
    "policy_family": "stage1",
    "mechanism": "P-A",
    "m_park": 0.0
  },
  "families_passing_p_a": [
    "stage1"
  ],
  "p0_passes": {
    "stage1": true
  },
  "monitor_candidate": null,
  "monitor_splits": [],
  "monitor_candidate_under_g0_dc": null,
  "confirmation": {
    "method": {
      "policy_family": "stage1",
      "mechanism": "P-A",
      "m_park": 0.0
    },
    "claim_1": {
      "passes": true,
      "reason": "",
      "means": {
        "stopped": 0.2,
        "violations": 1.2,
        "primary vs rule2": -7.768463656810868,
        "primary vs rule2 same contract": -7.774932099774607,
        "success": -0.011147540983606596
      },
      "quorum": {
        "stopped": 5,
        "violations": 5,
        "primary vs rule2": 5,
        "primary vs rule2 same contract": 5,
        "success": 5
      }
    },
    "a1": {
      "rule2": {
        "seeds": [
          -7.26609071274298,
          -8.311612903225807,
          -7.314565217391304,
          -7.487875536480686,
          -8.494516129032258
        ],
        "mean": -7.774932099774607,
        "quorum": 5,
        "holds": true
      },
      "rule3": {
        "seeds": [
          -4.667170626349892,
          -5.695913978494623,
          -4.670434782608696,
          -4.877789699570815,
          -5.878817204301075
        ],
        "mean": -5.15802525826502,
        "quorum": 5,
        "holds": true
      },
      "rule4": {
        "seeds": [
          -4.874730021598272,
          -5.930537634408601,
          -4.907608695652174,
          -5.111909871244635,
          -6.113440860215054
        ],
        "mean": -5.387645416623747,
        "quorum": 5,
        "holds": true
      }
    },
    "a3": {
      "p0_passes": true,
      "p0_reason": "",
      "p0_mean_violations": 1.8,
      "p_a_mean_violations": 1.2,
      "rule2_violations": 10
    },
    "robust": {
      "rules": {
        "rule 1": {
          "criterion": "primary vs rule2",
          "mean": -7.768463656810868,
          "quorum": 5,
          "holds": true
        },
        "rule 2": {
          "criterion": "success",
          "mean": -0.011147540983606596,
          "quorum": 5,
          "holds": true
        },
        "rule 3": {
          "criterion": "stopped",
          "mean": 0.2,
          "quorum": 5,
          "holds": true
        }
      },
      "robust": true,
      "reason": ""
    }
  }
}
```

P0 passes for stage1. Block 2's pre-stated reading applies: the hand-mode protocol was sufficient there, and the contract is not shown to be needed. P0 is not the method.

