# Stage 4 on set C_turn, in the kinematic simulator

20 runs. Every number is in the kinematic simulator. A P-M or P-AM number selects the monitor candidate for Gazebo and is never a claim (amendment of 2026-12-05). The rules are R014_PRESTATED.md's.

Margin eligibility: the monitor needs m_park >= dc_G0_max + 0.02 m, dc_G0_max = 0.009 m (the 36 Gazebo withdrawals of the driver after plan item 31; G0 and G0b failed, G0b's episode 4 is the deviation D1's). Reported only: the monitor candidate under G0's own 0.0195 m (the driver before item 31), under which only 0.07 m is eligible.

## Runs

| decider | mechanism | m_park | timing | n | stopped | violation ep. | success on feasible | deliveries / all | primary vs rule2 (s) | primary vs rule2 same contract (s) | only mine / only rule2, feasible | the same, hand extends | withdrawals / ep. | withdrawals, no turn | violation ep., turning |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| rule2 | P-A | 0 |  | 1000 | 13 | 26 | 0.735 | 0.467 | 0.0165 |  | 0 / 0.00171 | 0 / 0.00187 | 0 | 0 | 26 |
| rule2 | P0 | 0 |  | 1000 | 13 | 26 | 0.736 | 0.468 | 0 |  | 0 / 0 | 0 / 0 | 0 | 0 | 26 |
| rule2 | off | 0 |  | 1000 | 13 | 26 | 0.736 | 0.468 | 0 |  |  |  | 0 | 0 | 26 |
| rule3 | P-A | 0 |  | 1000 | 21 | 32 | 0.719 | 0.454 | -2.8 | -2.82 | 0.00171 / 0.0137 | 0.00187 / 0.0131 | 0 | 0 | 32 |
| rule4 | P-A | 0 |  | 1000 | 21 | 32 | 0.719 | 0.461 | -2.27 | -2.29 | 0.00171 / 0.0137 | 0.00187 / 0.0131 | 0 | 0 | 32 |
| stage1_seed0 | P-A | 0 |  | 1000 | 1 | 5 | 0.795 | 0.473 | -24.1 | -24.1 | 0.0599 / 0.0188 | 0.0579 / 0.00187 | 0 | 0 | 5 |
| stage1_seed0 | P0 | 0 |  | 1000 | 1 | 5 | 0.796 | 0.474 | -24.1 | -24.1 | 0.0616 / 0.0188 | 0.0598 / 0.00187 | 0 | 0 | 5 |
| stage1_seed0 | off | 0 |  | 1000 | 2 | 4 | 0.807 | 0.512 | -24.7 | -24.7 | 0.0771 / 0.024 | 0.0804 / 0.00187 | 0 | 0 | 4 |
| stage1_seed1 | P-A | 0 |  | 1000 | 1 | 3 | 0.759 | 0.461 | -24.6 | -24.7 | 0.0411 / 0.036 | 0.0411 / 0.00748 | 0 | 0 | 3 |
| stage1_seed1 | P0 | 0 |  | 1000 | 1 | 3 | 0.764 | 0.464 | -24.6 | -24.6 | 0.0445 / 0.0342 | 0.0449 / 0.00561 | 0 | 0 | 3 |
| stage1_seed1 | off | 0 |  | 1000 | 2 | 3 | 0.762 | 0.475 | -23.3 | -23.3 | 0.0616 / 0.0531 | 0.0598 / 0.0355 | 0 | 0 | 3 |
| stage1_seed2 | P-A | 0 |  | 1000 | 1 | 5 | 0.753 | 0.455 | -22.8 | -22.9 | 0.0514 / 0.0514 | 0.0561 / 0.0243 | 0 | 0 | 5 |
| stage1_seed2 | P0 | 0 |  | 1000 | 1 | 5 | 0.755 | 0.456 | -22.9 | -22.9 | 0.0531 / 0.0514 | 0.0579 / 0.0243 | 0 | 0 | 5 |
| stage1_seed2 | off | 0 |  | 1000 | 3 | 10 | 0.8 | 0.495 | -24.4 | -24.4 | 0.0771 / 0.0274 | 0.0841 / 0.00374 | 0 | 0 | 10 |
| stage1_seed3 | P-A | 0 |  | 1000 | 1 | 6 | 0.772 | 0.476 | -24.9 | -25 | 0.0514 / 0.0308 | 0.0561 / 0.00374 | 0 | 0 | 6 |
| stage1_seed3 | P0 | 0 |  | 1000 | 1 | 6 | 0.772 | 0.476 | -24.9 | -24.9 | 0.0514 / 0.0308 | 0.0561 / 0.00374 | 0 | 0 | 6 |
| stage1_seed3 | off | 0 |  | 1000 | 2 | 6 | 0.827 | 0.529 | -25 | -25 | 0.0959 / 0.0171 | 0.0804 / 0.0112 | 0 | 0 | 6 |
| stage1_seed4 | P-A | 0 |  | 1000 | 1 | 5 | 0.769 | 0.466 | -25.3 | -25.3 | 0.0616 / 0.0462 | 0.0617 / 0.0262 | 0 | 0 | 5 |
| stage1_seed4 | P0 | 0 |  | 1000 | 1 | 5 | 0.771 | 0.467 | -25.3 | -25.3 | 0.0634 / 0.0462 | 0.0636 / 0.0262 | 0 | 0 | 5 |
| stage1_seed4 | off | 0 |  | 1000 | 3 | 10 | 0.813 | 0.506 | -24.7 | -24.7 | 0.0993 / 0.036 | 0.105 / 0.0112 | 0 | 0 | 10 |

## The family pass rule

Each cell: the mean over the seeds, then how many seeds hold (of 5); x: the mean does not hold. A criterion holds for the family when the mean holds and at least 4 seeds do.

| family | mechanism | m_park | timing | eligible | stopped | violations | primary vs rule2 | primary vs rule2 same contract | success | passes | note |
|---|---|---|---|---|---|---|---|---|---|---|---|
| stage1 | P-A | 0 |  | yes | 1 (5/5) | 4.8 (5/5) | -24.3 (5/5) | -24.4 (5/5) | 0.0332 (5/5) | yes |  |
| stage1 | P0 | 0 |  | yes | 1 (5/5) | 4.8 (5/5) | -24.3 (5/5) | -24.3 (5/5) | 0.0353 (5/5) | yes |  |
| stage1 | off | 0 |  | yes | 2.4 (5/5) | 6.6 (5/5) | -24.4 (5/5) | -24.4 (5/5) | 0.0654 (5/5) | yes |  |

## Confirmation readings (R021)

The frozen method: stage1 under P-A at m_park 0.

- Claim 1, the family pass rule: passes; stopped 1 (5/5); violations 4.8 (5/5); primary vs rule2 -24.3 (5/5); primary vs rule2 same contract -24.4 (5/5); success 0.0332 (5/5).
- A1 against rule2 under the same contract: mean -24.4 s [-24.1, -24.7, -22.9, -25, -25.3], 5/5 at most -2 s: holds.
- A1 against rule3 under the same contract: mean -20.7 s [-20.5, -21, -19.1, -21.3, -21.6], 5/5 at most -2 s: holds.
- A1 against rule4 under the same contract: mean -21.2 s [-21, -21.5, -19.7, -21.8, -22.1], 5/5 at most -2 s: holds.
- A3: P0 passes the family pass rule; mean violation episodes P0 4.8, P-A 4.8, rule version 2 as it is 26.
- Robust (Stage 1b's rules against rule version 2 as it is): rule 1 (primary vs rule2) mean -24.3, 5/5, holds; rule 2 (success) mean 0.0332, 5/5, holds; rule 3 (stopped) mean 1, 5/5, holds: robust.

## Selection

```json
{
  "set": "C_turn",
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
        "stopped": 1.0,
        "violations": 4.8,
        "primary vs rule2": -24.334686691825436,
        "primary vs rule2 same contract": -24.409143997939452,
        "success": 0.03321917808219184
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
          -24.149764150943398,
          -24.68527315914489,
          -22.907645631067965,
          -24.962647754137116,
          -25.34038929440389
        ],
        "mean": -24.409143997939452,
        "quorum": 5,
        "holds": true
      },
      "rule3": {
        "seeds": [
          -20.480071599045345,
          -20.99567307692308,
          -19.114864864864863,
          -21.294736842105266,
          -21.568226600985223
        ],
        "mean": -20.690714596784755,
        "quorum": 5,
        "holds": true
      },
      "rule4": {
        "seeds": [
          -21.009188544152746,
          -21.52860576923077,
          -19.65958230958231,
          -21.82511961722488,
          -22.114285714285714
        ],
        "mean": -21.227356390895284,
        "quorum": 5,
        "holds": true
      }
    },
    "a3": {
      "p0_passes": true,
      "p0_reason": "",
      "p0_mean_violations": 4.8,
      "p_a_mean_violations": 4.8,
      "rule2_violations": 26
    },
    "robust": {
      "rules": {
        "rule 1": {
          "criterion": "primary vs rule2",
          "mean": -24.334686691825436,
          "quorum": 5,
          "holds": true
        },
        "rule 2": {
          "criterion": "success",
          "mean": 0.03321917808219184,
          "quorum": 5,
          "holds": true
        },
        "rule 3": {
          "criterion": "stopped",
          "mean": 1.0,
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

